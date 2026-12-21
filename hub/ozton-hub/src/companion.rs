//! Opt-in private connection used by the field companion.
mod http;
mod reference;
#[cfg(test)]
mod tests;

pub(crate) use reference::{ReferenceTrace, RobotReference};

use std::{
    collections::BTreeMap,
    fmt::Write,
    net::{Ipv4Addr, SocketAddr, TcpListener},
    sync::{Arc, Mutex},
    time::{Duration, Instant},
};

use serde::{Deserialize, Serialize};
use tokio::sync::oneshot;

pub(crate) const STALE_AFTER: Duration = Duration::from_secs(2);
const CAMERA_TTL: Duration = Duration::from_secs(30);
const MAX_CAMERAS: usize = 8;

#[derive(Clone)]
pub(crate) struct Frame {
    pub sequence: u64,
    pub width: usize,
    pub height: usize,
    pub rgba: Vec<u8>,
}

#[derive(Clone, Deserialize)]
pub(crate) struct Pose {
    pub sequence: u64,
    pub x_m: f32,
    pub y_m: f32,
    pub heading_rad: f32,
    pub projection: Option<Projection>,
    pub robot_reference: Option<RobotReference>,
}

#[derive(Clone, Deserialize)]
pub(crate) struct Projection {
    pub field_map: Option<crate::field_map::Identity>,
    pub frame_sequence: u64,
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
        self.frame_sequence != 0
            && self.height_m.is_finite()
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
    pub references: Arc<Mutex<ReferenceTrace>>,
}

impl Camera {
    pub fn current_reference(&self) -> Option<&RobotReference> {
        let aligned = self.alignment.as_deref()?;
        let pose = &self.pose.as_ref()?.value;
        let frame = &self.frame.as_ref()?.value;
        if aligned.is_stale()
            || aligned.value.frame.value.sequence != frame.sequence
            || aligned.value.pose.sequence != pose.sequence
        {
            return None;
        }
        pose.robot_reference.as_ref()
    }

    fn active(&self) -> bool {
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
}

#[derive(Default)]
struct Data {
    cameras: BTreeMap<String, Camera>,
    sessions: Vec<SessionStatus>,
}

pub(crate) struct Listener {
    pub address: SocketAddr,
    pub token: String,
    data: Arc<Mutex<Data>>,
    stop: Option<oneshot::Sender<()>>,
    worker: Option<std::thread::JoinHandle<()>>,
}

impl Listener {
    pub fn start(address: SocketAddr) -> Result<Self, String> {
        check_address(address)?;
        let mut random = [0; 24];
        getrandom::fill(&mut random).map_err(|error| error.to_string())?;
        let mut token = String::with_capacity(random.len() * 2);
        for byte in random {
            write!(token, "{byte:02x}").map_err(|error| error.to_string())?;
        }
        let listener = TcpListener::bind(address).map_err(|error| error.to_string())?;
        let address = listener.local_addr().map_err(|error| error.to_string())?;
        listener
            .set_nonblocking(true)
            .map_err(|error| error.to_string())?;
        let runtime = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .map_err(|error| error.to_string())?;
        let listener = {
            let _entered = runtime.enter();
            tokio::net::TcpListener::from_std(listener).map_err(|error| error.to_string())?
        };
        let (stop, stopped) = oneshot::channel();
        let data = Arc::new(Mutex::new(Data::default()));
        let router = http::router(token.clone(), Arc::clone(&data));
        let worker = std::thread::Builder::new()
            .name("ozton-hub-companion".into())
            .spawn(move || {
                runtime.block_on(async {
                    tokio::select! {
                        result = axum::serve(listener, router) => {
                            if let Err(error) = result {
                                crate::desktop_journal::event("ERROR", "companion", error.to_string());
                            }
                        }
                        _ = stopped => {}
                    }
                });
            })
            .map_err(|error| error.to_string())?;
        Ok(Self {
            address,
            token,
            data,
            stop: Some(stop),
            worker: Some(worker),
        })
    }

    pub fn cameras(&self) -> BTreeMap<String, Camera> {
        let mut data = self.data.lock().expect("companion data lock poisoned");
        data.cameras.retain(|_, camera| camera.active());
        data.cameras.clone()
    }

    pub fn publish(&self, sessions: Vec<SessionStatus>) {
        self.data
            .lock()
            .expect("companion data lock poisoned")
            .sessions = sessions;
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

fn check_address(address: SocketAddr) -> Result<(), String> {
    let allowed = match address.ip() {
        ip if ip.is_loopback() => true,
        std::net::IpAddr::V4(ip)
            if ip.octets()[0] == 100 && (64..=127).contains(&ip.octets()[1]) =>
        {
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
        "Use a loopback address or this host’s IPv4 address from tailscale ip -4".into()
    })
}
