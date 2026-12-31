//! Opt-in private connection used by the field companion.
mod approvals;
mod cameras;
mod controls;
pub(crate) mod fusion;
mod http;
mod identity;
mod journal;
mod pairing;
mod pose_wire;
mod poses;
mod recording;
mod robot;
mod stream;
pub(crate) use controls::Control;
pub(crate) use robot::RobotView;
mod reference;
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
pub(crate) use reference::RobotReference;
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

#[derive(Clone, Default)]
pub(crate) struct Camera {
    pub frame: Option<Sample<Arc<Frame>>>,
    pub pose: Option<Sample<Pose>>,
    pub alignment: Option<Arc<Sample<AlignedFrame>>>,
    last_pose_batch: Option<Arc<Vec<Pose>>>,
    last_reference: Option<RobotReference>,
    recording: Option<Arc<recording::Recording>>,
    recording_enabled: bool,
}

impl Camera {
    pub fn current_reference(&self) -> Option<&RobotReference> {
        let sample = self.pose.as_ref()?;
        if sample.received.elapsed() >= STALE_AFTER {
            return None;
        }
        sample.value.robot_reference.as_ref()
    }

    pub(crate) fn recording_checkpoint(&self) -> Option<u64> {
        self.recording.as_ref()?.native_bytes()
    }

    pub fn recording_session(&self) -> Option<Arc<ozton_analysis::log::Session>> {
        self.recording.as_ref()?.session()
    }

    pub fn recording_path(&self) -> Option<&Path> {
        Some(&self.recording.as_ref()?.path)
    }

    pub fn recording_enabled(&self) -> bool {
        self.recording_enabled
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
    runs_dir: Option<PathBuf>,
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
        let runs = project.join("runs");
        std::fs::create_dir_all(&runs)?;
        Self::bind(address, Some(project.canonicalize()?.join("runs")))
    }

    fn bind(address: SocketAddr, runs_dir: Option<PathBuf>) -> Result<Self, crate::HubError> {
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
            motion: direct && !pairing.images_only,
            approvals: (direct && pairing.mcp_approvals).then(Default::default),
            runs_dir,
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

    pub fn start_camera(&self, publisher: &str) -> Result<(), crate::HubError> {
        cameras::store(&self.data, publisher.to_owned(), |camera, _, _| {
            if !camera.active() || camera.recording_enabled {
                return Err(axum::http::StatusCode::CONFLICT);
            }
            camera.recording_enabled = true;
            Ok(axum::http::StatusCode::NO_CONTENT)
        })
        .map(|_| ())
        .map_err(|_| "Camera is unavailable or already recording".into())
    }

    pub fn stop_camera(
        &self,
        publisher: String,
    ) -> std::sync::mpsc::Receiver<Result<Option<PathBuf>, crate::HubError>> {
        let data = Arc::clone(&self.data);
        let (send, receive) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let mut recording = None;
            let result = cameras::store(&data, publisher, |camera, _, _| {
                camera.recording_enabled = false;
                recording = camera.recording.take();
                Ok(axum::http::StatusCode::NO_CONTENT)
            })
            .map_err(|status| {
                crate::HubError::from(format!("Could not close camera recording ({status})"))
            })
            .and_then(|_| {
                recording
                    .map(|recording| recording.finish().map(|()| recording.path.clone()))
                    .transpose()
                    .map_err(|error| {
                        crate::HubError::from(format!("Could not save camera recording: {error}"))
                    })
            });
            let _ = send.send(result);
        });
        receive
    }

    /// Start synchronized recording across all selected active iPhones together.
    /// Returns the number of cameras that began recording.
    pub fn start_cameras(&self, publishers: &[String]) -> Result<usize, crate::HubError> {
        let unique = fusion::normalize_selection(publishers);
        if unique.is_empty() {
            return Err("Select at least one iPhone camera".into());
        }
        let mut started = 0usize;
        for publisher in unique {
            let ok = cameras::store(&self.data, publisher, |camera, _, _| {
                if !camera.active() || camera.recording_enabled {
                    return Err(axum::http::StatusCode::CONFLICT);
                }
                camera.recording_enabled = true;
                Ok(axum::http::StatusCode::NO_CONTENT)
            })
            .is_ok();
            if ok {
                started += 1;
            }
        }
        if started == 0 {
            Err("No selected iPhone cameras are active and available to record".into())
        } else {
            Ok(started)
        }
    }

    /// Stop recording cleanly across all selected iPhones and return every saved `.log` path.
    pub fn stop_cameras(
        &self,
        publishers: Vec<String>,
    ) -> std::sync::mpsc::Receiver<Vec<Result<Option<PathBuf>, crate::HubError>>> {
        let data = Arc::clone(&self.data);
        let unique = fusion::normalize_selection(&publishers);
        let (send, receive) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let mut results = Vec::with_capacity(unique.len());
            for publisher in unique {
                let mut recording = None;
                let result = cameras::store(&data, publisher, |camera, _, _| {
                    camera.recording_enabled = false;
                    recording = camera.recording.take();
                    Ok(axum::http::StatusCode::NO_CONTENT)
                })
                .map_err(|status| {
                    crate::HubError::from(format!("Could not close camera recording ({status})"))
                })
                .and_then(|_| {
                    recording
                        .map(|recording| recording.finish().map(|()| recording.path.clone()))
                        .transpose()
                        .map_err(|error| {
                            crate::HubError::from(format!(
                                "Could not save camera recording: {error}"
                            ))
                        })
                });
                results.push(result);
            }
            let _ = send.send(results);
        });
        receive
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
