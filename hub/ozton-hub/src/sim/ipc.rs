//! Receive live simulator IPC. Route observations and firmware telemetry
//! through the common OZLOG recording and replay pipeline.

use std::{
    io::{ErrorKind, Read},
    path::PathBuf,
    sync::{mpsc, Arc, Mutex},
    thread,
    time::{Duration, Instant},
};

use ozton_analysis::recording::SimulationClock;
use ozton_simulator::{
    local_socket::UnixListener,
    protocol::{FrameDecoder, TruthSnapshot, MSG_LIVE_SCENE},
    SimHardwareStats,
};

pub use crate::replay::capture::View as SimView;
mod capture;
mod commands;
mod connection;
pub use commands::SimCommand;
mod hardware;
mod viewport;
use capture::{record, Capture, Telemetry};
pub(super) use hardware::HardwareReadings;
pub(crate) use viewport::LiveViewport;

const SCENE_INTERVAL: Duration = Duration::from_millis(25);

/// Lightweight live status snapshot for the Simulation toolbar & driver-input gate.
/// All telemetry (pose, velocity, joints, pieces, score) lives in the unified `Session`.
#[derive(Clone, Default)]
pub struct SimStatus {
    pub time_s: f64,
    pub colliding: bool,
    pub competition: ozton_simulator::competition::Snapshot,
    pub received: bool,
    pub behavior_draft_ready: bool,
    pub stats: Option<Arc<SimHardwareStats>>,
    pub(super) stats_received_at: Option<Instant>,
    pub(crate) hardware: HardwareReadings,
}

impl From<&TruthSnapshot> for SimStatus {
    fn from(s: &TruthSnapshot) -> Self {
        Self {
            time_s: s.time_us as f64 * 1e-6,
            colliding: s.colliding,
            competition: s.competition,
            received: true,
            ..Self::default()
        }
    }
}

pub struct IpcBridge {
    pub capture_path: PathBuf,
    pub status: Arc<Mutex<SimStatus>>,
    pub view: Arc<Mutex<Arc<SimView>>>,
    pub viewport: Arc<LiveViewport>,
    cmd_tx: mpsc::Sender<SimCommand>,
    pub worker: thread::JoinHandle<Result<(), crate::HubError>>,
}

impl IpcBridge {
    pub fn bind(
        socket_path: PathBuf,
        capture_path: PathBuf,
        robot: Option<String>,
        game: ozton_simulator::games::ProjectGame,
        field: &'static str,
        output: ozton_simulator::launch::Output,
    ) -> Result<Self, crate::HubError> {
        let _ = std::fs::remove_file(&socket_path);
        let listener = UnixListener::bind(&socket_path)
            .map_err(|e| format!("Could not bind sim IPC socket: {e}"))?;
        listener
            .set_nonblocking(true)
            .map_err(|e| format!("Could not configure sim IPC socket: {e}"))?;

        let status = Arc::new(Mutex::new(SimStatus::default()));
        let view = Arc::new(Mutex::new(Arc::new(SimView::default())));
        let viewport = Arc::new(LiveViewport::default());
        let worker_viewport = Arc::clone(&viewport);
        let (cmd_tx, cmd_rx) = mpsc::channel::<SimCommand>();

        let t_status = Arc::clone(&status);
        let t_view = Arc::clone(&view);
        let cap_path = capture_path.clone();
        let sock_cleanup = socket_path.clone();

        let worker = thread::spawn(move || {
            let result = run_bridge(
                listener,
                cap_path,
                t_status,
                t_view,
                worker_viewport,
                cmd_rx,
                SimulationClock::new(robot.as_deref())
                    .map(|clock| clock.with_game(game).with_field(field)),
                output,
            );
            let _ = std::fs::remove_file(&sock_cleanup);
            result
        });

        Ok(Self {
            capture_path,
            status,
            view,
            viewport,
            cmd_tx,
            worker,
        })
    }

    pub fn try_send(&self, cmd: SimCommand) -> bool {
        self.cmd_tx.send(cmd).is_ok()
    }

    pub fn send(&self, cmd: SimCommand) {
        self.try_send(cmd);
    }
}

#[allow(clippy::too_many_arguments)]
fn run_bridge(
    listener: UnixListener,
    capture_path: PathBuf,
    status: Arc<Mutex<SimStatus>>,
    view: Arc<Mutex<Arc<SimView>>>,
    viewport: Arc<LiveViewport>,
    cmd_rx: mpsc::Receiver<SimCommand>,
    clock: std::io::Result<SimulationClock>,
    mut output: ozton_simulator::launch::Output,
) -> Result<(), crate::HubError> {
    let mut connection = connection::Connection::accept(listener, cmd_rx)?;
    let mut capture = clock.and_then(|clock| Capture::open(&capture_path, view, &clock));
    if let Err(error) = &capture {
        crate::app::journal::event(
            "ERROR",
            "sim",
            format!("opening recording {}: {error}", capture_path.display()),
        );
    }
    let mut frames = FrameDecoder::with_capacity(16_384);
    let mut tmp = [0u8; 16_384];
    let mut last_scene = Instant::now();
    let mut telemetry = Telemetry::new();
    let mut write_error = None;

    // A normal robot exit can race a final control write. Read through EOF
    // before deciding whether any part of the recording was lost.
    let transfer = 'transfer: loop {
        if write_error.is_none() {
            write_error = connection.send_commands(&viewport).err();
        }
        let idle = match connection.stream.read(&mut tmp) {
            Ok(0) => break frames.finish(),
            Ok(n) => {
                frames.push(&tmp[..n]);
                false
            }
            Err(error) if error.kind() == ErrorKind::Interrupted => continue,
            Err(error) if error.kind() == ErrorKind::WouldBlock => {
                if let Some(error) = write_error {
                    break Err(error);
                }
                true
            }
            Err(error) => break Err(error),
        };

        while let Some((kind, body)) = match frames.next_telemetry() {
            Ok(value) => value,
            Err(error) => break 'transfer Err(error),
        } {
            use ozton_simulator::protocol::{MSG_BEHAVIOR_DRAFT_READY, MSG_OZLOG, MSG_STDOUT};
            if kind == MSG_LIVE_SCENE {
                viewport.receive(body);
                connection.sample_pending = false;
            } else if kind == MSG_BEHAVIOR_DRAFT_READY && body.is_empty() {
                if let Ok(mut state) = status.lock() {
                    state.behavior_draft_ready = true;
                }
            } else if kind == MSG_STDOUT {
                if let Err(error) = output.read_until(body, |bytes| {
                    telemetry.receive(MSG_OZLOG, bytes, &status, &mut capture);
                }) {
                    break 'transfer Err(error);
                }
            } else {
                telemetry.receive(kind, body, &status, &mut capture);
            }
        }

        if last_scene.elapsed() >= SCENE_INTERVAL {
            record(&mut capture, |cap| cap.file.publish());
            last_scene = Instant::now();
        }

        if idle {
            thread::sleep(Duration::from_millis(4));
        }
    };
    drop(connection);
    capture
        .and_then(|mut capture| capture.file.finish())
        .map_err(|error| format!("Could not save simulator recording: {error}"))?;
    Ok(transfer.map_err(|error| format!("Recording is incomplete: {error}"))?)
}
