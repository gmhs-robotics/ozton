//! Opt-in private connection used by the field companion.
mod http;
#[cfg(test)]
mod tests;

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

#[derive(Clone, Copy, Deserialize)]
pub(crate) struct Pose {
    pub sequence: u64,
    pub x_m: f32,
    pub y_m: f32,
    pub heading_rad: f32,
}

#[derive(Clone)]
pub(crate) struct Sample<T> {
    pub received: Instant,
    pub value: T,
}

#[derive(Clone, Default)]
pub(crate) struct Camera {
    pub frame: Option<Sample<Arc<Frame>>>,
    pub pose: Option<Sample<Pose>>,
}

impl Camera {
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
            .name("field-companion".into())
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
