//! Unix-socket IPC receiver for `ozton-sim` telemetry, converting all simulator
//! events (`ROBOT_POSE`, `SIM_PIECES`, `JOINT_POSITION`, `SIM_SCORE`) and robot
//! `MSG_SERIAL` diagnostics into ONE unified binary `.log` stream and `Session`.

use std::{
    io::{ErrorKind, Read},
    path::PathBuf,
    sync::{mpsc, Arc, Mutex},
    thread,
    time::{Duration, Instant},
};

use ozton_sim_core::{
    local_socket::UnixListener,
    protocol::{encode_frame, FrameDecoder, TruthSnapshot, CMD_SAMPLE_SCENE, MSG_LIVE_SCENE},
    SimHardwareStats,
};
use ozton_sim_opt::recording::SimulationClock;

pub use crate::desktop_capture::View as SimView;
mod capture;
mod commands;
use commands::flush_frame;
pub use commands::SimCommand;
mod hardware;
mod viewport;
use capture::{record, Capture, Telemetry};
pub(super) use hardware::HardwareReadings;
pub(crate) use viewport::LiveViewport;

const RECORDING_CHECKPOINT_INTERVAL: Duration = Duration::from_millis(25);

/// Lightweight live status snapshot for the Simulation toolbar & driver-input gate.
/// All telemetry (pose, velocity, joints, pieces, score) lives in the unified `Session`.
#[derive(Clone, Default)]
pub struct SimStatus {
    pub time_s: f64,
    pub colliding: bool,
    pub comp_status: u32,
    pub received: bool,
    pub stats: Option<Arc<SimHardwareStats>>,
    pub(crate) hardware: HardwareReadings,
}

impl From<&TruthSnapshot> for SimStatus {
    fn from(s: &TruthSnapshot) -> Self {
        Self {
            time_s: s.time_us as f64 * 1e-6,
            colliding: s.colliding,
            comp_status: s.comp_status,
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
    pub worker: thread::JoinHandle<Result<(), String>>,
}

impl IpcBridge {
    pub fn bind(
        socket_path: PathBuf,
        capture_path: PathBuf,
        robot: Option<String>,
        game: ozton_sim_core::games::ProjectGame,
        field: &'static str,
        output: ozton_sim_core::launch::Output,
    ) -> Result<Self, String> {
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

    pub fn send(&self, cmd: SimCommand) {
        let _ = self.cmd_tx.send(cmd);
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
    mut output: ozton_sim_core::launch::Output,
) -> Result<(), String> {
    let wait_start = Instant::now();
    let mut stream = loop {
        match listener.accept() {
            Ok((s, _)) => {
                let _ = s.set_nonblocking(true);
                break s;
            }
            Err(e) if e.kind() == ErrorKind::WouldBlock => {
                if wait_start.elapsed() > Duration::from_secs(8)
                    || matches!(
                        cmd_rx.try_recv(),
                        Ok(SimCommand::Quit) | Err(mpsc::TryRecvError::Disconnected)
                    )
                {
                    return Err("Simulator ended before recording telemetry".into());
                }
                thread::sleep(Duration::from_millis(10));
            }
            Err(error) => return Err(format!("Could not open simulator telemetry: {error}")),
        }
    };

    let mut capture = match clock.and_then(|clock| Capture::open(&capture_path, view, &clock)) {
        Ok(capture) => Some(capture),
        Err(error) => {
            crate::desktop_journal::event(
                "ERROR",
                "sim",
                format!("opening recording {}: {error}", capture_path.display()),
            );
            None
        }
    };
    let mut frames = FrameDecoder::with_capacity(16_384);
    let mut tmp = [0u8; 4096];
    let mut last_checkpoint = Instant::now();
    let mut sample_pending = false;
    let mut telemetry = Telemetry::new();

    let mut quit = false;
    let mut pending = Vec::new();
    let mut write_failed = false;
    loop {
        // Keep draining telemetry even when the child is slow to read commands.
        while !write_failed {
            if let Err(error) = flush_frame(&mut stream, &mut pending) {
                crate::desktop_journal::event(
                    "ERROR",
                    "sim",
                    format!("writing simulator IPC: {error}"),
                );
                write_failed = true;
                break;
            }
            if !pending.is_empty() || quit {
                break;
            }
            let command = match cmd_rx.try_recv() {
                Ok(cmd) => cmd,
                Err(mpsc::TryRecvError::Disconnected) => SimCommand::Quit,
                Err(mpsc::TryRecvError::Empty) => {
                    if !sample_pending && viewport.take_request() {
                        sample_pending = true;
                        pending = encode_frame(CMD_SAMPLE_SCENE, &[]);
                        continue;
                    }
                    break;
                }
            };
            quit = matches!(command, SimCommand::Quit);
            if let Some(frame) = command.frame() {
                pending = frame;
            }
        }

        // 2. Read incoming framed messages
        let mut got_data = false;
        let mut eof = false;
        loop {
            match stream.read(&mut tmp) {
                Ok(0) => {
                    eof = true;
                    break;
                }
                Ok(n) => {
                    frames.push(&tmp[..n]);
                    got_data = true;
                }
                Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                Err(error) => {
                    crate::desktop_journal::event(
                        "ERROR",
                        "sim",
                        format!("reading simulator IPC: {error}"),
                    );
                    eof = true;
                    break;
                }
            }
        }

        // 3. Parse complete IPC frames and write every event into the unified binary `.log` stream
        while let Some((kind, body)) = frames.next_frame() {
            use ozton_sim_core::protocol::{MSG_OZLOG, MSG_STDOUT};
            if kind == MSG_LIVE_SCENE {
                viewport.receive(body);
                sample_pending = false;
            } else if kind == MSG_STDOUT {
                if let Err(error) = output.read_until(body, |bytes| {
                    telemetry.receive(MSG_OZLOG, bytes, &status, &mut capture);
                }) {
                    crate::desktop_journal::event(
                        "ERROR",
                        "sim",
                        format!("reading robot stdout: {error}"),
                    );
                }
            } else {
                telemetry.receive(kind, body, &status, &mut capture);
            }
        }

        // CMD_QUIT makes the simulator flush its output before exiting. Drain through EOF.
        if eof || write_failed {
            break;
        }

        // 4. Make new recording bytes available to the inspector.
        if last_checkpoint.elapsed() >= RECORDING_CHECKPOINT_INTERVAL {
            record(&mut capture, |cap| cap.file.publish());
            last_checkpoint = Instant::now();
        }

        if !got_data {
            thread::sleep(Duration::from_millis(4));
        }
    }
    drop(stream);
    capture
        .ok_or("Simulator recording writer failed")?
        .file
        .finish()
        .map_err(|error| format!("Could not save simulator recording: {error}"))
}

#[cfg(test)]
mod tests;
