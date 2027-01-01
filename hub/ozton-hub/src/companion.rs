//! Opt-in private connection used by the field companion.
mod approvals;
mod cameras {
    //! Serialize uploads per publisher while readers use the last committed snapshot.
    use std::{
        collections::BTreeMap,
        sync::{
            atomic::{AtomicBool, Ordering},
            Arc, Mutex,
        },
    };

    use axum::http::StatusCode;

    use super::{Camera, Data, MAX_CAMERAS};

    #[derive(Default)]
    pub(super) struct CameraSlot {
        pub(super) snapshot: Camera,
        writer: Arc<Mutex<()>>,
    }

    impl Data {
        fn prune_cameras(&mut self) {
            self.cameras.retain(|_, slot| {
                // Only explicit revocation can retire a slot during an upload.
                slot.snapshot.active()
                    || slot.snapshot.recording_enabled()
                    || Arc::strong_count(&slot.writer) > 1
            });
        }

        pub(super) fn camera_snapshots(&mut self) -> BTreeMap<String, Camera> {
            self.prune_cameras();
            self.cameras
                .iter()
                .filter(|(_, slot)| slot.snapshot.active() || slot.snapshot.recording_enabled())
                .map(|(id, slot)| (id.clone(), slot.snapshot.clone()))
                .collect()
        }
    }

    pub(super) fn store(
        data: &Mutex<Data>,
        id: String,
        revoked: Option<&AtomicBool>,
        update: impl FnOnce(&mut Camera, &str) -> Result<StatusCode, StatusCode>,
    ) -> Result<StatusCode, StatusCode> {
        let lock_data = || data.lock().expect("companion data lock poisoned");
        let writer = {
            let mut data = lock_data();
            // A request may have authenticated before revocation and finished uploading after it.
            if revoked.is_some_and(|flag| flag.load(Ordering::Acquire)) {
                return Err(StatusCode::UNAUTHORIZED);
            }
            data.prune_cameras();
            if data.cameras.len() >= MAX_CAMERAS && !data.cameras.contains_key(&id) {
                return Err(StatusCode::TOO_MANY_REQUESTS);
            }
            let slot = data.cameras.entry(id.clone()).or_default();
            Arc::clone(&slot.writer)
        };

        let _writing = writer
            .lock()
            .expect("companion camera writer lock poisoned");
        let current = |slot: &&mut CameraSlot| Arc::ptr_eq(&slot.writer, &writer);
        let mut camera = lock_data()
            .cameras
            .get_mut(&id)
            .filter(current)
            .ok_or(StatusCode::UNAUTHORIZED)?
            .snapshot
            .clone();
        let result = update(&mut camera, &id);
        lock_data()
            .cameras
            .get_mut(&id)
            .filter(current)
            .ok_or(StatusCode::UNAUTHORIZED)?
            .snapshot = camera;
        result
    }
}
mod controls {
    //! Restricted to replay transport and cancellation of this project's simulation jobs.
    use std::time::Duration;

    use axum::{
        extract::{Request, State},
        http::StatusCode,
    };
    use serde::Deserialize;
    use tokio::sync::oneshot;

    use super::{http, identity::Pairing, Listener};

    #[derive(Deserialize)]
    #[serde(tag = "action", rename_all = "snake_case", deny_unknown_fields)]
    pub(crate) enum Control {
        Cancel { job: String },
        Play { session: u64 },
        Pause { session: u64 },
        Seek { session: u64, seconds: f64 },
        Step { session: u64, forward: bool },
    }

    pub(crate) struct Pending {
        pub command: Control,
        pub reply: oneshot::Sender<bool>,
    }

    impl Listener {
        pub fn controls_enabled(&self) -> bool {
            self.data.lock().unwrap().controls
        }

        pub fn set_controls(&self, enabled: bool) -> Result<(), crate::HubError> {
            if self.certificate_fingerprint.is_none() {
                return Err("Pair over private HTTPS first".into());
            }
            Pairing::update(&self.token, |p| p.controls = enabled)?;
            let mut data = self.data.lock().unwrap();
            data.controls = enabled;
            data.commands.clear();
            Ok(())
        }

        pub fn next_control(&self) -> Option<Pending> {
            self.data.lock().unwrap().commands.pop_front()
        }
    }

    pub(super) async fn submit(
        State(state): State<http::Connection>,
        request: Request,
    ) -> Result<StatusCode, StatusCode> {
        let body = http::body(request, "application/json", 512).await?;
        let command: Control =
            serde_json::from_slice(&body).map_err(|_| StatusCode::BAD_REQUEST)?;
        let (reply, result) = oneshot::channel();
        {
            let mut data = state.data.lock().unwrap();
            if !data.controls {
                return Err(StatusCode::FORBIDDEN);
            }
            if let Control::Cancel { job } = command {
                let root = data.project_root.as_deref().ok_or(StatusCode::NOT_FOUND)?;
                return ozton_simulation_runner::batch::jobs::cancel_scoped(&job, Some(root))
                    .map(|_| StatusCode::NO_CONTENT)
                    .ok_or(StatusCode::NOT_FOUND);
            }
            if data.commands.len() >= 8 {
                return Err(StatusCode::TOO_MANY_REQUESTS);
            }
            data.commands.push_back(Pending { command, reply });
        }
        match tokio::time::timeout(Duration::from_secs(2), result).await {
            Ok(Ok(true)) => Ok(StatusCode::NO_CONTENT),
            _ => Err(StatusCode::CONFLICT),
        }
    }
}
pub(crate) mod fusion;
mod http;
mod identity;
mod journal {
    //! Bounded, authenticated iPhone events in the desktop Hub journal.
    use std::time::{Duration, Instant};

    use axum::{
        extract::{Path, Request, State},
        http::StatusCode,
    };
    use serde::Deserialize;

    use super::http::{body, validate_id, Connection};

    #[derive(Deserialize)]
    struct Batch {
        events: Vec<Event>,
    }

    #[derive(Deserialize)]
    struct Event {
        time_unix_ms: u64,
        level: Level,
        component: Component,
        message: String,
    }

    #[derive(Deserialize)]
    #[serde(rename_all = "UPPERCASE")]
    enum Level {
        Info,
        Warn,
        Error,
    }

    #[derive(Deserialize)]
    #[serde(rename_all = "snake_case")]
    enum Component {
        Scanner,
        Connection,
        Capture,
    }

    pub(super) async fn ingest(
        State(state): State<Connection>,
        Path(id): Path<String>,
        request: Request,
    ) -> Result<StatusCode, StatusCode> {
        validate_id(&id)?;
        let bytes = body(request, "application/json", 8 * 1024).await?;
        let batch: Batch = serde_json::from_slice(&bytes).map_err(|_| StatusCode::BAD_REQUEST)?;
        if !(1..=16).contains(&batch.events.len())
            || batch.events.iter().any(|event| {
                event.time_unix_ms == 0
                    || event.message.is_empty()
                    || event.message.chars().count() > 256
                    || event.message.chars().any(char::is_control)
            })
        {
            return Err(StatusCode::BAD_REQUEST);
        }

        {
            let mut data = state.data.lock().expect("companion data lock poisoned");
            if data
                .last_diagnostic_batch
                .is_some_and(|last| last.elapsed() < Duration::from_millis(100))
            {
                return Err(StatusCode::TOO_MANY_REQUESTS);
            }
            data.last_diagnostic_batch = Some(Instant::now());
        }
        tokio::task::spawn_blocking(move || {
            let messages: Vec<_> = batch
                .events
                .into_iter()
                .map(|event| {
                    let level = match event.level {
                        Level::Info => "INFO",
                        Level::Warn => "WARN",
                        Level::Error => "ERROR",
                    };
                    let component = match event.component {
                        Component::Scanner => "scanner",
                        Component::Connection => "connection",
                        Component::Capture => "capture",
                    };
                    (
                        level,
                        format!(
                            "{id} {component} captured_at_ms={} {}",
                            event.time_unix_ms, event.message
                        ),
                    )
                })
                .collect();
            let events: Vec<_> = messages
                .iter()
                .map(|(level, message)| ozton_analysis::journal::Event {
                    level,
                    source: "iPhone",
                    message,
                })
                .collect();
            crate::app::journal::receive(&events).map_err(|error| {
                eprintln!("iPhone diagnostic batch could not be saved: {error}");
                StatusCode::SERVICE_UNAVAILABLE
            })
        })
        .await
        .map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)??;
        Ok(StatusCode::NO_CONTENT)
    }
}
mod pairing;
mod pose_wire;
mod poses;

mod robot;
mod stream;
pub(crate) use controls::Control;
pub(crate) use robot::RobotView;
mod tls;

use std::{
    collections::BTreeMap,
    net::{Ipv4Addr, SocketAddr, TcpListener},
    path::{Path, PathBuf},
    sync::{Arc, Mutex},
    time::{Duration, Instant},
};

pub(crate) use identity::{forget, remove_saved_phone, saved_listener};
pub(crate) use pairing::PairingCode;
use serde::{Deserialize, Serialize};
use tokio::sync::oneshot;

pub(crate) const STALE_AFTER: Duration = Duration::from_secs(2);
const CAMERA_TTL: Duration = Duration::from_secs(30);
// Allow for the iPhone's 1.5-second poll interval and 3-second request timeout.
const STATUS_TTL: Duration = Duration::from_secs(6);
pub(crate) const MAX_CAMERAS: usize = 8;

#[derive(Clone)]
pub(crate) struct Frame {
    pub sequence: u64,
    pub width: usize,
    pub height: usize,
    pub rgba: Vec<u8>,
}

#[derive(Clone, Deserialize, PartialEq)]
pub(crate) struct Pose {
    pub sequence: u64,
    pub x_m: f32,
    pub y_m: f32,
    pub heading_rad: f32,
    pub capture_time_unix_us: Option<u64>,
    pub field_map: Option<crate::field_map::Identity>,
    pub projection: Option<Projection>,
    pub viewpoint: Option<Projection>,
    pub robot_reference: Option<RobotReference>,
}

#[derive(Clone, Deserialize, PartialEq)]
pub(crate) struct Projection {
    pub field_map: Option<crate::field_map::Identity>,
    pub frame_sequence: Option<u64>,
    pub image_aspect_ratio: Option<f32>,
    pub height_m: f32,
    pub forward: [f32; 3],
    pub up: [f32; 3],
    pub fx: f32,
    pub fy: f32,
    pub cx: f32,
    pub cy: f32,
}

impl Projection {
    fn valid(&self) -> bool {
        const BASIS_TOLERANCE: f32 = 0.01;
        let forward = crate::render3d::Vec3::from_array(self.forward);
        let up = crate::render3d::Vec3::from_array(self.up);
        self.height_m.is_finite()
            && self.height_m > 0.0
            && [self.fx, self.fy]
                .into_iter()
                .all(|f| f > 0.0 && (2.0 * f).is_finite())
            && [self.cx, self.cy]
                .into_iter()
                .all(|c| (0.0..=1.0).contains(&c))
            && (forward.length_squared() - 1.0).abs() < BASIS_TOLERANCE
            && (up.length_squared() - 1.0).abs() < BASIS_TOLERANCE
            && forward.dot(up).abs() < BASIS_TOLERANCE
    }
}

#[derive(Clone)]
pub(crate) struct Sample<T> {
    pub received: Instant,
    pub value: T,
}

pub(crate) struct AlignedFrame {
    pub frame: Sample<Arc<Frame>>,
    pub pose: Pose,
    pub projection: Projection,
}

impl Sample<AlignedFrame> {
    pub fn is_stale(&self) -> bool {
        self.received.elapsed() >= STALE_AFTER || self.value.frame.received.elapsed() >= STALE_AFTER
    }
}

#[derive(Default)]
struct CameraHistory {
    rows: std::collections::VecDeque<crate::log::Row>,
    snapshot: Option<(Instant, usize, Arc<crate::log::Session>)>,
}

#[derive(Clone, Default)]
pub(crate) struct Camera {
    pub frame: Option<Sample<Arc<Frame>>>,
    pub pose: Option<Sample<Pose>>,
    pub alignment: Option<Arc<Sample<AlignedFrame>>>,
    last_pose_batch: Option<Arc<Vec<Pose>>>,
    pub feed: ozton_workspace::field::Feed,
    history: Arc<Mutex<CameraHistory>>,
}

impl Camera {
    pub fn current_reference(&self) -> Option<&RobotReference> {
        let sample = self.pose.as_ref()?;
        if sample.received.elapsed() >= STALE_AFTER {
            return None;
        }
        sample.value.robot_reference.as_ref()
    }

    pub fn history(&self) -> Option<Arc<ozton_analysis::log::Session>> {
        let history = self.history.lock().ok()?;
        let line = history.rows.back()?.line;
        if let Some((when, through, session)) = &history.snapshot {
            if *through == line || when.elapsed() < Duration::from_millis(100) {
                return Some(session.clone());
            }
        }
        let rows = history.rows.iter().cloned().collect();
        drop(history);
        let session = Arc::new(crate::log::Session::from_rows(rows, 0));
        self.history.lock().ok()?.snapshot = Some((Instant::now(), line, session.clone()));
        Some(session)
    }
    pub fn recording_enabled(&self) -> bool {
        self.feed.recording()
    }

    pub(crate) fn active(&self) -> bool {
        self.frame
            .as_ref()
            .is_some_and(|sample| sample.received.elapsed() < CAMERA_TTL)
            || self
                .pose
                .as_ref()
                .is_some_and(|sample| sample.received.elapsed() < CAMERA_TTL)
    }
}

#[derive(Serialize)]
pub(crate) struct SessionStatus {
    pub id: u64,
    pub title: String,
    pub kind: &'static str,
    #[serde(skip)]
    pub frame: Option<FieldSnapshot>,
    #[serde(skip)]
    pub viewport: Option<Arc<crate::sim::LiveViewport>>,
    #[serde(skip)]
    pub recording: Option<Arc<crate::log::Session>>,
    pub playing: bool,
}

#[derive(Clone, Copy, Serialize, PartialEq)]
pub(crate) struct FieldSnapshot {
    #[serde(skip)]
    pub entity: u64,
    #[serde(skip)]
    pub policy: ozton_scene::resolution::Policy,
    #[serde(skip)]
    pub clockwise: bool,
    #[serde(skip)]
    pub layout: crate::scene::FieldLayout,
    pub seconds: f64,
    pub duration: f64,
    pub pose: Option<[f32; 3]>,
    pub source: Option<&'static str>,
}

#[derive(Default)]
struct Data {
    approvals: Option<approvals::Requests>,
    controls: bool,
    motion: bool,
    motion_sessions: Arc<()>,
    commands: std::collections::VecDeque<controls::Pending>,
    agents: Vec<ozton_workspace::instance::Agent>,
    cameras: BTreeMap<String, cameras::CameraSlot>,
    sessions: Vec<SessionStatus>,
    project_root: Option<PathBuf>,
    robot_tag: Option<ozton_analysis::project::RobotTag>,
    robot: Option<RobotView>,
    robot_tags: Vec<ozton_analysis::project::RobotTag>,
    last_diagnostic_batch: Option<Instant>,
    last_status_poll: Option<Instant>,
}

pub(crate) struct Listener {
    pub address: SocketAddr,
    pub token: String,
    phones: Arc<Mutex<pairing::Phones>>,
    pub certificate_fingerprint: Option<String>,
    data: Arc<Mutex<Data>>,
    stop: Option<oneshot::Sender<()>>,
    worker: Option<std::thread::JoinHandle<()>>,
}

impl Listener {
    pub fn start_live(address: SocketAddr) -> Result<Self, crate::HubError> {
        Self::bind(address, None)
    }

    pub fn start_recording(address: SocketAddr, project: &Path) -> Result<Self, crate::HubError> {
        Self::bind(address, Some(project.canonicalize()?))
    }

    fn bind(address: SocketAddr, project_root: Option<PathBuf>) -> Result<Self, crate::HubError> {
        let direct = !address.ip().is_loopback();
        if !matches!(address.ip(), std::net::IpAddr::V4(ip) if ip.is_private()) {
            check_address(address)?;
        }
        let listener = if direct {
            tls::bind(address)
        } else {
            TcpListener::bind(address)
        }?;
        let address = listener.local_addr()?;
        let (mut pairing, fresh) = identity::Pairing::open(address)?;
        let identity = direct.then(|| pairing.identity()).transpose()?;
        let token = pairing.token.clone();
        let certificate_fingerprint = identity.as_ref().map(|tls| tls.fingerprint().to_owned());
        listener.set_nonblocking(true)?;
        let runtime = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()?;
        let listener = {
            let _entered = runtime.enter();
            tokio::net::TcpListener::from_std(listener)?
        };
        let (stop, stopped) = oneshot::channel();
        let data = Arc::new(Mutex::new(Data {
            controls: direct && pairing.controls,
            motion: direct,
            approvals: (direct && pairing.mcp_approvals).then(Default::default),
            project_root,
            ..Data::default()
        }));
        let save = direct && (fresh || pairing.paused);
        pairing.paused = false;
        let phones = Arc::new(Mutex::new(pairing::Phones::new(&pairing)));
        let router = http::router(token.clone(), Arc::clone(&data), Arc::clone(&phones));
        let worker = std::thread::Builder::new()
            .name("ozton-hub-companion".into())
            .spawn(move || {
                runtime.block_on(async {
                    let serve = async {
                        match identity {
                            Some(identity) => identity.serve(listener, router).await,
                            None => axum::serve(listener, router).await,
                        }
                    };
                    tokio::select! {
                        result = serve => {
                            if let Err(error) = result {
                                crate::app::journal::event("ERROR", "companion", error.to_string());
                            }
                        }
                        _ = stopped => {}
                    }
                });
            })?;
        let running = Self {
            address,
            token,
            certificate_fingerprint,
            phones,
            data,
            stop: Some(stop),
            worker: Some(worker),
        };
        if save {
            pairing.save()?;
        }
        Ok(running)
    }

    pub fn cameras(&self) -> BTreeMap<String, Camera> {
        self.data
            .lock()
            .expect("companion data lock poisoned")
            .camera_snapshots()
    }

    pub fn has_motion_sessions(&self) -> bool {
        let data = self.data.lock().unwrap();
        data.motion && Arc::strong_count(&data.motion_sessions) > 1
    }

    pub fn has_recent_status_poll(&self) -> bool {
        self.data
            .lock()
            .expect("companion data lock poisoned")
            .last_status_poll
            .is_some_and(|received| received.elapsed() < STATUS_TTL)
    }

    pub fn url(&self) -> String {
        let scheme = if self.certificate_fingerprint.is_some() {
            "https"
        } else {
            "http"
        };
        format!("{scheme}://{}", self.address)
    }

    pub fn publish(
        &self,
        robot: Option<RobotView>,
        sessions: Vec<SessionStatus>,
        robot_tags: Vec<ozton_analysis::project::RobotTag>,
    ) {
        let mut data = self.data.lock().expect("companion data lock poisoned");
        let valid: Vec<_> = robot_tags
            .into_iter()
            .filter(|tag| tag.validate().is_ok())
            .collect();
        data.robot = robot.map(|mut next| {
            next.publish(data.robot.as_ref());
            next
        });
        data.sessions = sessions;
        data.robot_tag = valid.first().copied();
        data.robot_tags = valid;
    }
}

impl Drop for Listener {
    fn drop(&mut self) {
        if let Some(stop) = self.stop.take() {
            let _ = stop.send(());
        }
        if let Some(worker) = self.worker.take() {
            let _ = worker.join();
        }
    }
}

pub(crate) fn tailscale_range(ip: Ipv4Addr) -> bool {
    ip.octets()[0] == 100 && (64..=127).contains(&ip.octets()[1])
}

fn check_address(address: SocketAddr) -> Result<(), crate::HubError> {
    let allowed = match address.ip() {
        ip if ip.is_loopback() => true,
        std::net::IpAddr::V4(ip) if tailscale_range(ip) => {
            std::process::Command::new("tailscale")
                .args(["ip", "-4"])
                .output()
                .ok()
                .filter(|output| output.status.success())
                .and_then(|output| String::from_utf8(output.stdout).ok())
                .and_then(|output| output.trim().parse::<Ipv4Addr>().ok())
                == Some(ip)
        }
        _ => false,
    };
    allowed.then_some(()).ok_or_else(|| {
        "Use this host’s private Wi-Fi, USB tether, Tailscale IPv4, or loopback address".into()
    })
}

#[cfg(test)]
mod tests;

#[cfg(test)]
mod job_tests;

#[derive(Clone, Debug, Deserialize, PartialEq)]
pub(crate) struct RobotReference {
    pub lock_id: String,
    pub tag_id: u16,
    pub capture_unix_us: u64,
    pub x_m: f32,
    pub y_m: f32,
    pub heading_rad: f32,
    pub confidence: f32,
    pub reprojection_rmse_px: f32,
    #[serde(skip)]
    pub uncertainty: ozton_log::PoseUncertainty,
}

impl RobotReference {
    fn valid(&self) -> bool {
        self.lock_id.len() == 36
            && self.lock_id.bytes().enumerate().all(|(index, byte)| {
                if [8, 13, 18, 23].contains(&index) {
                    byte == b'-'
                } else {
                    byte.is_ascii_digit() || (b'a'..=b'f').contains(&byte)
                }
            })
            && (200..=255).contains(&self.tag_id)
            && (1..=(1_u64 << 53)).contains(&self.capture_unix_us)
            && self.x_m.is_finite()
            && self.y_m.is_finite()
            && (-std::f32::consts::PI..=std::f32::consts::PI).contains(&self.heading_rad)
            && (0.0..=1.0).contains(&self.confidence)
            && self.reprojection_rmse_px.is_finite()
            && self.reprojection_rmse_px >= 0.0
    }
}
