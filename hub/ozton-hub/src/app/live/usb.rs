use std::{
    sync::{mpsc, Arc, Mutex},
    thread,
    time::{Duration, Instant},
};

use ozton_diagnostics::transport::Receiver;
use ozton_log::{self as wire, Packet, Value};
use vex_v5_serial::{
    serial::{find_devices, SerialDevice, SerialError},
    Connection,
};

use super::control::{self, Control, Report};
pub(crate) use crate::replay::capture::View;
use crate::replay::capture::{History, Preview};

const POLL_INTERVAL: Duration = Duration::from_millis(5);
const REPLY_TIMEOUT: Duration = Duration::from_millis(300);
const RETRY_MIN: Duration = Duration::from_millis(100);
const RETRY_MAX: Duration = Duration::from_secs(2);

// The pinned serial library reports "Packet timeout" for missing USER_READ replies.
fn packet_timeout(error: &impl std::fmt::Display) -> bool {
    error.to_string().eq_ignore_ascii_case("Packet timeout")
}

fn retryable_read(error: &SerialError) -> bool {
    matches!(
        error,
        SerialError::Timeout | SerialError::Nack(_) | SerialError::DecodeError(_)
    )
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
const SCENE_INTERVAL: Duration = Duration::from_millis(16);
const HISTORY_INTERVAL: Duration = Duration::from_millis(350);

#[derive(Clone, Copy)]
pub(super) struct Sample {
    pub position: [f32; 3],
    pub registered: Option<bool>,
    pub trusted: bool,
    pub received: Instant,
}

pub(super) fn scan() -> mpsc::Receiver<Result<Vec<ozton_v5::V5DeviceInfo>, crate::HubError>> {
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
            .map_err(|e| crate::HubError::from(format!("Controller discovery failed. {e}")));
        match &result {
            Ok(devices) => {
                let labels: Vec<String> =
                    devices.iter().map(ozton_v5::V5DeviceInfo::label).collect();
                crate::app::journal::event(
                    "INFO",
                    "usb",
                    format!("discovered devices: {labels:?}"),
                );
            }
            Err(error) => crate::app::journal::event("ERROR", "usb", error.to_string()),
        }
        let _ = tx.send(result);
    });
    rx
}

pub(super) enum Event {
    Opened,
    ControlError(String),
    Retrying,
    Recovered,
    Closed(Result<(), crate::HubError>),
}

pub(super) struct Stream {
    pub control: Arc<Mutex<Control>>,
    pub port: String,
    pub events: mpsc::Receiver<Event>,
    pub latest: Arc<Mutex<Option<Sample>>>,
    pub view: Arc<Mutex<Arc<View>>>,
    pub feed: ozton_workspace::field::Feed,
    stop: Option<mpsc::Sender<()>>,
}

impl Stream {
    pub fn open(port: String) -> Self {
        let (send, events) = mpsc::channel();
        let (stop, cancel) = mpsc::channel();
        let latest = Arc::new(Mutex::new(None));
        let sample = Arc::clone(&latest);
        let control = Arc::new(Mutex::new(Control::default()));
        let field = Arc::clone(&control);
        let system_port = port.clone();
        let view = Arc::new(Mutex::new(Arc::new(View::default())));
        let published = Arc::clone(&view);
        let feed = ozton_workspace::field::Feed::default();
        let producer = feed.clone();
        thread::spawn(move || {
            crate::app::journal::event("INFO", "usb", format!("opening port={system_port}"));
            let run = || -> Result<(), crate::HubError> {
                let rt = ozton_analysis::io_runtime()?;
                rt.block_on(async {
                    let device = find_devices()?.into_iter().find(|d| match d {
                        SerialDevice::Controller { system_port: p } | SerialDevice::Brain { system_port: p, .. } => p == &system_port,
                        _ => false,
                    }).ok_or("Selected V5 device disappeared")?;
                    let direct = matches!(&device, SerialDevice::Brain { .. });
                    let (mut serial, mut controller) = if direct {
                        (Some(device.connect(REPLY_TIMEOUT)?), None)
                    } else {
                        (None, Some(ozton_v5::controller::Controller::open(&system_port)?))
                    };
                    let state = || field.lock().map_err(|_| "Field control state unavailable");
                    state()?.controller = !direct;
                    let mut recording = Capture::open(producer, published)?;
                    crate::app::journal::event("INFO", "usb", format!("opened direct_brain={direct}"));
                    if send.send(Event::Opened).is_err() {
                        return Ok(());
                    }
                    let mut buffer = [0u8; 4096];

                    let mut last_history = Instant::now();
                    let mut last_scene = Instant::now();
                    let mut last_diagnostic = Instant::now();
                    let mut raw_bytes = 0u64;
                    let mut timeouts = 0u64;
                    let mut corrupt_replies = 0u64;
                    let mut polls = 0u64;
                    let mut nonempty = 0u64;
                    let mut padding = 0u64;
                    let mut peak_chunk = 0usize;
                    let mut poses = 0u64;
                    let mut last_pose_time: Option<Instant> = None;
                    let mut interval_bytes = 0u64;
                    let mut retry = LinkRetry::default();
                    let mut direct_eofs = 0u32;
                    let result: Result<(), crate::HubError> = async { loop {
                        if !matches!(cancel.try_recv(), Err(mpsc::TryRecvError::Empty)) {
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
                                    match dev.connect(REPLY_TIMEOUT) {
                                        Ok(conn) => {
                                            serial = Some(conn);
                                            direct_eofs = 0;
                                            let missed = retry.received();
                                            crate::app::journal::event("INFO", "usb", format!("direct Brain USB reconnected after {missed} attempt(s)"));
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
                                            crate::app::journal::event("WARN", "usb", "direct Brain USB stream hit EOF; reconnecting");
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
                                        crate::app::journal::event("WARN", "usb", format!("direct Brain read error ({e}); reconnecting"));
                                        Vec::new()
                                    }
                                    Err(_) => {
                                        timeouts += 1;
                                        Vec::new()
                                    }
                                }
                            }
                        } else {
                            let connection = controller.as_mut().ok_or("Controller disconnected")?;
                            let request = state()?.next(Instant::now());
                            if let Some((mode, seconds)) = request {
                                let response = control::send(connection, mode, seconds).await;
                                state()?.complete(response.is_ok(), Instant::now());
                                if let Err(error) = response {
                                    let message = format!("{error}. Mode unconfirmed. Check the robot.");
                                    crate::app::journal::event("ERROR", "usb", &message);
                                    send.send(Event::ControlError(message)).map_err(|_| "USB view closed")?;
                                }
                                continue;
                            }
                            match connection.poll_user().await {
                                Ok(None) => continue,
                                Ok(Some(data)) => {
                                    let missed = retry.received();
                                    if missed > 0 {
                                        crate::app::journal::event("INFO", "usb", format!("controller USER_READ recovered after {missed} missed replies"));
                                        send.send(Event::Recovered).map_err(|_| "USB view closed")?;
                                    }
                                    if data.iter().all(|&byte| byte == 0) {
                                        backoff = Duration::from_millis(25);
                                    }
                                    data
                                }
                                Err(error) if retryable_read(&error) => {
                                    if matches!(error, SerialError::DecodeError(_)) {
                                        corrupt_replies += 1;
                                        recording.corrupt_reply()?;
                                    } else {
                                        timeouts += 1;
                                    }
                                    backoff = retry.missed();
                                    if retry.consecutive == 2 {
                                        send.send(Event::Retrying).map_err(|_| "USB view closed")?;
                                    }
                                    if retry.consecutive == 1 {
                                        crate::app::journal::event("WARN", "usb", format!("controller USER_READ unavailable ({error}); keeping capture open, retrying in {} ms", backoff.as_millis()));
                                    } else if retry.consecutive.is_power_of_two() {
                                        crate::app::journal::event("WARN", "usb", format!("controller still waiting: consecutive={} corrupt={corrupt_replies}, retry in {} ms", retry.consecutive, backoff.as_millis()));
                                    }
                                    Vec::new()
                                }
                                Err(error) => return Err(format!("controller USER_READ failed: {error}").into()),
                            }
                        };
                        raw_bytes += data.len() as u64;
                        interval_bytes += data.len() as u64;
                        polls += 1;
                        if !data.is_empty() { nonempty += 1; }
                        padding += data.iter().filter(|&&byte| byte == 0).count() as u64;
                        peak_chunk = peak_chunk.max(data.len());
                        let pose = recording.push(&data)?;
                        state()?.report = recording.report;
                        if let Some(pose) = pose {
                            poses += 1;
                            last_pose_time = Some(Instant::now());
                            if let Ok(mut latest) = sample.lock() { *latest = Some(pose); }
                        }
                        if last_diagnostic.elapsed() >= Duration::from_secs(5) {
                            let rate = interval_bytes as f64 / last_diagnostic.elapsed().as_secs_f64();
                            let pose_age_ms = last_pose_time.map(|t| t.elapsed().as_millis());
                            crate::app::journal::event("INFO", "usb", format!("port={system_port} raw_bytes={raw_bytes} rate_Bps={rate:.1} polls={polls} nonempty={nonempty} zero_padding={padding} max_chunk={peak_chunk} poses={poses} pose_age_ms={pose_age_ms:?} received_bytes={} rows={} rejected={} timeouts={timeouts} corrupt_replies={corrupt_replies}", recording.history.bytes(), recording.rows, recording.receiver.rejected));
                            last_diagnostic = Instant::now();
                            interval_bytes = 0;
                        }
                        let checkpoint = last_history.elapsed() >= HISTORY_INTERVAL;
                        if checkpoint || last_scene.elapsed() >= SCENE_INTERVAL {
                            recording.preview.publish();
                            last_scene = Instant::now();
                        }
                        if checkpoint {
                            recording.history.publish()?;
                            last_history = Instant::now();
                        }
                        if !direct || data.is_empty() {
                            let until = Instant::now() + backoff;
                            while Instant::now() < until {
                                if !matches!(cancel.try_recv(), Err(mpsc::TryRecvError::Empty)) {
                                    return Ok(());
                                }
                                if state()?.due(Instant::now()) {
                                    break;
                                }
                                tokio::time::sleep(until.saturating_duration_since(Instant::now()).min(Duration::from_millis(50))).await;
                            }
                        }
                    } }.await;
                    let mut stopped = Ok(());
                    if !direct && state()?.engaged() {
                        if let Some(connection) = controller.as_mut() {
                            stopped = control::send(connection, wire::CompetitionMode::Disabled, 0).await;
                        }
                    }
                    drop(controller);
                    drop(serial);
                    let saved = recording.history.finish();
                    if let Err(error) = stopped {
                        return Err(format!("Disable unconfirmed. Check the robot immediately. {error}").into());
                    }
                    result?;
                    saved.map_err(crate::HubError::from)
                })
            };
            let result = run();
            match &result {
                Ok(()) => {
                    crate::app::journal::event("INFO", "usb", format!("closed port={system_port}"))
                }
                Err(error) => crate::app::journal::event(
                    "ERROR",
                    "usb",
                    format!("port={system_port}: {error}"),
                ),
            }
            let _ = send.send(Event::Closed(result));
        });
        Self {
            control,
            port,
            events,
            latest,
            view,
            feed,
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

struct Capture {
    report: Report,
    receiver: Receiver,
    history: History,
    feed: ozton_workspace::field::Feed,
    preview: Preview,
    rows: u64,
}
impl Capture {
    fn open(
        feed: ozton_workspace::field::Feed,
        view: Arc<Mutex<Arc<View>>>,
    ) -> std::io::Result<Self> {
        let mut metadata = Vec::new();
        wire::Source::PhysicalHardware.encode(&mut metadata, 0)?;
        feed.set_metadata(metadata.clone());
        Ok(Self {
            report: Report::default(),
            receiver: Receiver::default(),
            preview: Preview::new(view.clone(), &metadata),
            history: History::open(view, &metadata)?,
            feed,
            rows: 0,
        })
    }
    fn corrupt_reply(&mut self) -> std::io::Result<()> {
        // A missing chunk invalidates any partial envelope, even at a frame boundary.
        let rejected = self.receiver.rejected.saturating_add(1);
        self.receiver = Receiver::default();
        self.receiver.rejected = rejected;
        self.history.set_rejected(rejected);
        self.gap(1)
    }

    fn push(&mut self, data: &[u8]) -> std::io::Result<Option<Sample>> {
        let mut result = Ok(());
        let mut latest = None;
        let file = &mut self.history;
        let rows = &mut self.rows;
        let rejected = self.receiver.rejected;
        self.receiver.push(data, |packet| {
            if packet.stream_id() == 0
                && wire::Source::from_packet(&packet) == Some(wire::Source::PhysicalHardware)
            {
                return;
            }
            self.report.observe(&packet, Instant::now());
            if result.is_ok() {
                self.feed.publish(packet.bytes());
                result = file.append(packet.bytes());
                if result.is_ok() {
                    self.preview.push_usb(&packet);
                    *rows += 1;
                }
            }
            if let Some(pose) = pose(&packet) {
                latest = Some(pose);
            }
        });
        self.history.set_rejected(self.receiver.rejected);
        result?;
        let lost = self.receiver.rejected.saturating_sub(rejected);
        if lost > 0 {
            self.gap(lost)?;
        }
        Ok(latest)
    }

    fn gap(&mut self, lost: u64) -> std::io::Result<()> {
        let mut gap = Vec::new();
        wire::encode(
            &mut gap,
            "TELEMETRY_GAP",
            None,
            [("corrupt_frames", Value::Unsigned(lost))],
        )?;
        self.feed.publish(&gap);
        self.history.append(&gap)?;
        self.preview.append(&gap);
        self.rows += 1;
        Ok(())
    }
}
impl Drop for Capture {
    fn drop(&mut self) {
        crate::app::journal::event(
            "INFO",
            "usb",
            format!(
                "capture closed bytes={} rows={} rejected={}",
                self.history.bytes(),
                self.rows,
                self.receiver.rejected
            ),
        );
    }
}

fn pose(frame: &Packet) -> Option<Sample> {
    let pose = frame.robot_pose()?;
    if pose.method != wire::PoseMethod::Estimated {
        return None;
    }
    let position = [pose.x_m as f32, pose.y_m as f32, pose.heading_rad as f32];
    let registered = frame.fields().find_map(|field| match field {
        ("registered", Value::Bool(value)) => Some(value),
        _ => None,
    });
    let trusted = frame
        .fields()
        .any(|field| field == ("trusted", Value::Bool(true)));
    position.iter().all(|x| x.is_finite()).then(|| Sample {
        position,
        registered,
        trusted,
        received: Instant::now(),
    })
}

#[test]
fn usb_motion_reaches_the_view_before_a_disk_checkpoint() {
    let view = Arc::new(Mutex::new(Arc::new(View::default())));
    let mut capture = Capture::open(Default::default(), view.clone()).unwrap();
    let mut frame = Vec::new();
    let mut bytes = Vec::new();
    for ms in [20, 40] {
        wire::encode(
            &mut frame,
            "SHAFTS",
            Some(Duration::from_millis(ms)),
            [("seq", Value::Unsigned(ms / 20))],
        )
        .unwrap();
        ozton_diagnostics::transport::wrap(&frame, &mut bytes);
        for chunk in bytes.chunks(7) {
            capture.push(chunk).unwrap();
        }
    }
    capture.preview.publish();
    let snapshot = view.lock().unwrap().clone();
    assert_eq!(snapshot.rows, 0);
    let scene = snapshot
        .live_scene
        .as_ref()
        .expect("motion still waits for history");
    assert_eq!(scene.streams["SHAFTS"].len(), 2);
    assert_eq!(scene.duration, 0.020);
    capture.history.finish().unwrap();
    assert_eq!(view.lock().unwrap().session.streams["SHAFTS"].len(), 2);
}

#[test]
fn fragmented_robot_status_reaches_field_control_and_recording() {
    use ozton_log::{CompetitionMode, CompetitionSource, CompetitionStatus, CompetitionSystem};
    let view = Arc::new(Mutex::new(Arc::new(View::default())));
    let mut capture = Capture::open(Default::default(), view.clone()).unwrap();
    let mut frame = Vec::new();
    let mut bytes = Vec::new();
    for (source, mode) in [
        (CompetitionSource::Robot, CompetitionMode::Disabled),
        (CompetitionSource::Field, CompetitionMode::DriverControl),
    ] {
        let status = CompetitionStatus {
            mode,
            system: CompetitionSystem::FieldControl,
        };
        wire::encode(
            &mut frame,
            CompetitionStatus::KIND,
            Some(Duration::from_millis(10)),
            status.fields(source),
        )
        .unwrap();
        ozton_diagnostics::transport::wrap(&frame, &mut bytes);
        for chunk in bytes.chunks(7) {
            capture.push(chunk).unwrap();
        }
    }
    let mut control = Control::default();
    control.report = capture.report;
    let now = Instant::now();
    assert_eq!(
        control.status(now).reported,
        Some(CompetitionMode::Disabled)
    );
    assert_eq!(control.status(now + super::STALE_AFTER).reported, None);
    capture.history.finish().unwrap();
    let snapshot = view.lock().unwrap();
    for source in ["robot", "field"] {
        let key = format!("COMPETITION_STATUS [source={source}]");
        assert_eq!(snapshot.session.streams.get(&key).map(Vec::len), Some(1));
    }
}

#[test]
fn unregistered_pose_is_recorded_before_localization_is_trusted() {
    let view = Arc::new(Mutex::new(Arc::new(View::default())));
    let mut capture = Capture::open(Default::default(), view.clone()).unwrap();
    let mut packet = Vec::new();
    let mut bytes = Vec::new();
    for (index, registered) in [false, true].into_iter().enumerate() {
        wire::RobotPose::new(wire::PoseMethod::Estimated, [0.1, 0.2, 0.3])
            .encode(
                &mut packet,
                Duration::from_secs(index as u64),
                [
                    ("registered", Value::Bool(registered)),
                    ("trusted", Value::Bool(registered)),
                ],
            )
            .unwrap();
        ozton_diagnostics::transport::wrap(&packet, &mut bytes);
        let sample = capture.push(&bytes).unwrap().unwrap();
        assert_eq!(sample.registered, Some(registered));
        assert_eq!(sample.trusted, registered);
    }
    capture.history.finish().unwrap();
    assert_eq!(
        view.lock()
            .unwrap()
            .session
            .rows
            .iter()
            .filter(|row| row.kind == "ROBOT_POSE")
            .count(),
        2
    );
}

#[test]
fn controller_discards_bad_checksum_without_ending_capture() {
    assert!(!retryable_read(&SerialError::IoError(
        std::io::ErrorKind::BrokenPipe.into()
    )));

    let view = Arc::new(Mutex::new(Arc::new(View::default())));
    let mut capture = Capture::open(Default::default(), view.clone()).unwrap();
    let mut packet = Vec::new();
    let mut frame = Vec::new();
    wire::encode(
        &mut packet,
        "SHAFTS",
        Some(Duration::from_millis(10)),
        [("seq", Value::Unsigned(1))],
    )
    .unwrap();
    ozton_diagnostics::transport::wrap(&packet, &mut frame);
    let (head, tail) = frame.split_at(frame.len() / 2);
    capture.push(head).unwrap();
    capture.corrupt_reply().unwrap();
    capture.push(tail).unwrap();
    capture.push(&frame).unwrap();
    capture.history.finish().unwrap();
    let snapshot = view.lock().unwrap();
    assert_eq!(snapshot.session.streams["SHAFTS"].len(), 1);
    assert_eq!(
        snapshot
            .session
            .rows
            .iter()
            .filter(|row| row.kind == "TELEMETRY_GAP")
            .count(),
        1
    );
}
