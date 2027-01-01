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
use ozton_simulation_runner::batch::jobs::Route;
use ozton_simulator::{
    competition::RunMode,
    local_socket::UnixListener,
    protocol::{FrameDecoder, SimSpeed, TruthSnapshot, MSG_LIVE_SCENE},
    SimHardwareStats,
};

pub use crate::replay::capture::View as SimView;
mod capture {
    use std::{
        io,
        sync::{Arc, Mutex},
    };

    use ozton_analysis::recording::{SceneDecoder, SceneFrame, SimulationClock};
    use ozton_log::Decoder;
    use ozton_simulator::protocol::MSG_SERIAL;

    use super::{SimStatus, SimView};
    use crate::replay::capture::SimulationHistory;

    pub(super) struct Capture {
        pub history: SimulationHistory,
        feed: ozton_workspace::field::Feed,
    }

    impl Capture {
        pub fn open(
            feed: ozton_workspace::field::Feed,
            view: Arc<Mutex<Arc<SimView>>>,
            clock: &SimulationClock,
        ) -> io::Result<Self> {
            let mut source = Vec::new();
            clock.encode_source(&mut source)?;
            feed.set_metadata(source.clone());
            Ok(Self {
                history: SimulationHistory::open(view, &source)?,
                feed,
            })
        }
    }

    pub(super) fn record(
        capture: &mut io::Result<Capture>,
        write: impl FnOnce(&mut Capture) -> io::Result<()>,
    ) {
        if let Ok(Err(error)) = capture.as_mut().map(write) {
            crate::app::journal::event(
                "ERROR",
                "sim",
                format!("updating simulation history: {error}"),
            );
            *capture = Err(error);
        }
    }

    pub(super) struct Telemetry {
        receiver: Decoder,
        scene: SceneDecoder,
    }

    impl Telemetry {
        pub fn new() -> Self {
            Self {
                receiver: Decoder::default(),
                scene: SceneDecoder::default(),
            }
        }

        pub fn receive(
            &mut self,
            kind: u8,
            body: &[u8],
            status: &Mutex<SimStatus>,
            capture: &mut io::Result<Capture>,
        ) {
            if kind == MSG_SERIAL {
                self.receiver.push(body);
                for packet in self.receiver.by_ref() {
                    if matches!(packet.kind(), "MOTOR" | "BATTERY") {
                        if let Ok(mut st) = status.lock() {
                            st.hardware.receive(&packet);
                        }
                    }
                    record(capture, |cap| {
                        cap.feed.publish(packet.bytes());
                        cap.history.append(packet.bytes())
                    });
                }
                if let Ok(cap) = capture.as_mut() {
                    cap.history.set_rejected(self.receiver.corrupt() as u64);
                }
                return;
            }
            let group = match self.scene.receive(kind, body) {
                Ok(Some(group)) => group,
                Ok(None) => return,
                Err(error) => return record(capture, |_| Err(error)),
            };
            record(capture, |cap| {
                cap.feed.publish(group.records);
                cap.history.append(group.records)
            });
            let Some(frame) = group.frame else { return };
            match frame {
                SceneFrame::Hardware(stats) => {
                    if let Ok(mut st) = status.lock() {
                        st.stats = Some(Arc::new(stats));
                        st.stats_received_at = Some(std::time::Instant::now());
                    }
                }
                SceneFrame::Truth(snap) => {
                    if let Ok(mut st) = status.lock() {
                        st.time_s = snap.time_us as f64 * 1e-6;
                        st.colliding = snap.colliding;
                        st.competition = snap.competition;
                        st.received = true;
                    }
                }
                _ => {}
            }
        }
    }
}
mod commands {
    //! Outbound simulator commands and resumable frame writes.
    use std::io::{ErrorKind, Write};

    use ozton_simulator::{
        protocol::{
            encode_frame, ControllerInput, SimSpeed, CMD_CONTROLLER, CMD_QUIT, CMD_RESET_POSE,
            CMD_RESET_WORLD, CMD_SET_COMP, CMD_SET_SPEED, CMD_TOUCH,
        },
        SimFidelity,
    };

    pub enum SimCommand {
        PieceDrag(ozton_simulator::protocol::PieceDrag),
        GameAction(String),
        SetCompetition(u32),
        RunMatch(ozton_simulator::competition::MatchTiming),
        Touch(i16, i16),
        ResetPose(f64, f64, f64),
        SetSpeed(SimSpeed),
        Controller(ControllerInput),
        LoadBehaviors(Vec<u8>),
        ResetWorld,
        Recharge,
        Cool,
        Fidelity(SimFidelity),
        Quit,
    }

    impl SimCommand {
        pub(super) fn frame(self) -> Option<Vec<u8>> {
            Some(match self {
                SimCommand::SetCompetition(flags) => {
                    encode_frame(CMD_SET_COMP, &[(flags & 0xFF) as u8])
                }
                SimCommand::RunMatch(timing) => encode_frame(
                    ozton_simulator::protocol::CMD_RUN_MATCH,
                    &serde_json::to_vec(&timing).ok()?,
                ),
                SimCommand::PieceDrag(action) => encode_frame(
                    ozton_simulator::protocol::CMD_PIECE_DRAG,
                    &serde_json::to_vec(&action).ok()?,
                ),
                SimCommand::GameAction(id) => {
                    encode_frame(ozton_simulator::protocol::CMD_GAME_ACTION, id.as_bytes())
                }
                SimCommand::Touch(x, y) => {
                    let [xl, xh] = x.to_le_bytes();
                    let [yl, yh] = y.to_le_bytes();
                    encode_frame(CMD_TOUCH, &[xl, xh, yl, yh])
                }
                SimCommand::ResetPose(x, y, h) => {
                    let mut payload = [0u8; 24];
                    payload[0..8].copy_from_slice(&x.to_le_bytes());
                    payload[8..16].copy_from_slice(&y.to_le_bytes());
                    payload[16..24].copy_from_slice(&h.to_le_bytes());
                    encode_frame(CMD_RESET_POSE, &payload)
                }
                SimCommand::SetSpeed(speed) => encode_frame(CMD_SET_SPEED, &speed.encode()),
                SimCommand::Controller(input) => encode_frame(CMD_CONTROLLER, &input.encode()),
                SimCommand::LoadBehaviors(json) => {
                    encode_frame(ozton_simulator::protocol::CMD_LOAD_BEHAVIORS, &json)
                }
                SimCommand::Recharge => {
                    encode_frame(ozton_simulator::protocol::CMD_RECHARGE_BATTERY, &[])
                }
                SimCommand::Cool => encode_frame(ozton_simulator::protocol::CMD_COOL_MOTORS, &[]),
                SimCommand::Fidelity(value) => {
                    let json = serde_json::to_vec(&value).ok()?;
                    encode_frame(ozton_simulator::protocol::CMD_SET_FIDELITY, &json)
                }
                SimCommand::ResetWorld => encode_frame(CMD_RESET_WORLD, &[]),
                Self::Quit => encode_frame(CMD_QUIT, &[]),
            })
        }
    }

    /// Never start a second frame while a partial write is waiting for socket capacity.
    pub(super) fn flush_frame(
        writer: &mut impl Write,
        pending: &mut Vec<u8>,
    ) -> std::io::Result<()> {
        while !pending.is_empty() {
            match writer.write(pending) {
                Ok(0) => return Err(ErrorKind::WriteZero.into()),
                Ok(n) => {
                    pending.drain(..n);
                }
                Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                Err(e) => return Err(e),
            }
        }
        Ok(())
    }

    #[test]
    fn competition_sequence_round_trips_through_live_ipc() {
        use ozton_simulator::{
            competition::MatchTiming,
            protocol::{decode_command, FrameDecoder, HubCommand},
        };
        let timing = MatchTiming {
            ready_s: 0,
            autonomous_s: 320,
            intermission_s: 0,
            driver_s: 0,
        };
        let frame = SimCommand::RunMatch(timing).frame().unwrap();
        let mut decoder = FrameDecoder::with_capacity(frame.len());
        decoder.push(&frame);
        let (kind, body) = decoder.next_frame().unwrap();
        assert!(
            matches!(decode_command(kind, body), Some(HubCommand::RunMatch(decoded)) if timing == decoded)
        );
    }
}
mod connection;
pub use commands::SimCommand;
mod hardware {
    use std::collections::BTreeMap;

    use ozton_analysis::log::Row;
    use ozton_log::Packet;

    #[derive(Clone, Default)]
    pub(crate) struct HardwareReadings {
        pub battery_capacity: Option<f64>,
        pub motors: BTreeMap<u8, MotorReading>,
    }

    #[derive(Clone)]
    pub(crate) struct MotorReading {
        pub temperature_c: Option<f64>,
        pub current_a: Option<f64>,
        pub rpm: Option<f64>,
        pub over_temp: bool,
        pub current_limited: bool,
    }

    impl HardwareReadings {
        pub(super) fn receive(&mut self, packet: &Packet) {
            match packet.kind() {
                "BATTERY" => {
                    self.battery_capacity = Row::from_packet(packet, 0).num("capacity");
                }
                "MOTOR" => {
                    let row = Row::from_packet(packet, 0);
                    if let Some(port) = row
                        .unsigned("port")
                        .and_then(|port| u8::try_from(port).ok())
                    {
                        self.motors.insert(
                            port,
                            MotorReading {
                                temperature_c: row.num("temp_c"),
                                current_a: row.num("current_a"),
                                rpm: row.num("rpm"),
                                over_temp: row.num("over_temp") == Some(1.0),
                                current_limited: row.num("current_limited") == Some(1.0),
                            },
                        );
                    }
                }
                _ => {}
            }
        }
    }
}
mod viewport {
    use std::sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex,
    };

    use ozton_simulator::protocol::LiveScene;

    /// The viewport requests a sample when drawing and uses the latest completed
    /// response. Slow IPC can coalesce requests without blocking the renderer.
    #[derive(Default)]
    pub(crate) struct LiveViewport {
        requested: AtomicBool,
        latest: Mutex<Option<Arc<LiveScene>>>,
    }

    impl LiveViewport {
        pub fn sample(&self) -> Option<Arc<LiveScene>> {
            self.requested.store(true, Ordering::Relaxed);
            self.latest.lock().unwrap().clone()
        }

        pub(super) fn take_request(&self) -> bool {
            self.requested.swap(false, Ordering::Relaxed)
        }

        pub(super) fn receive(&self, body: &[u8]) {
            if let Some(scene) = LiveScene::decode(body) {
                *self.latest.lock().unwrap() = Some(Arc::new(scene));
            }
        }
    }
}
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
    pub status: Arc<Mutex<SimStatus>>,
    pub view: Arc<Mutex<Arc<SimView>>>,
    pub viewport: Arc<LiveViewport>,
    cmd_tx: mpsc::Sender<SimCommand>,
    pub worker: thread::JoinHandle<Result<(), crate::HubError>>,
}

impl IpcBridge {
    pub fn bind(
        socket_path: PathBuf,
        producer: ozton_workspace::field::Feed,
        robot: Option<String>,
        game: ozton_simulator::games::ProjectGame,
        field: &'static str,
        start: Option<(Route, RunMode, SimSpeed)>,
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
        let sock_cleanup = socket_path.clone();

        let worker = thread::spawn(move || {
            let result = run_bridge(
                listener,
                producer,
                t_status,
                t_view,
                worker_viewport,
                cmd_rx,
                SimulationClock::new(robot.as_deref())
                    .map(|clock| clock.with_game(game).with_field(field)),
                start,
            );
            let _ = std::fs::remove_file(&sock_cleanup);
            result
        });

        Ok(Self {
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
    feed: ozton_workspace::field::Feed,
    status: Arc<Mutex<SimStatus>>,
    view: Arc<Mutex<Arc<SimView>>>,
    viewport: Arc<LiveViewport>,
    cmd_rx: mpsc::Receiver<SimCommand>,
    clock: std::io::Result<SimulationClock>,
    start: Option<(Route, RunMode, SimSpeed)>,
) -> Result<(), crate::HubError> {
    let mut connection = connection::Connection::accept(listener, cmd_rx)?;
    let mut capture = Ok(Capture::open(feed, view, &clock?)?);
    let mut frames = FrameDecoder::with_capacity(16_384);
    let mut startup = start
        .map(|(route, mode, speed)| connection.start_route(&route, mode, speed))
        .transpose()?;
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
        let idle = if let Some(startup) = startup.take() {
            frames.push(&startup);
            false
        } else {
            match connection.stream.read(&mut tmp) {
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
            }
        };

        while let Some((kind, body)) = match frames.next_telemetry() {
            Ok(value) => value,
            Err(error) => break 'transfer Err(error),
        } {
            use ozton_simulator::protocol::MSG_BEHAVIOR_DRAFT_READY;
            if kind == MSG_LIVE_SCENE {
                viewport.receive(body);
                connection.sample_pending = false;
            } else if kind == MSG_BEHAVIOR_DRAFT_READY && body.is_empty() {
                if let Ok(mut state) = status.lock() {
                    state.behavior_draft_ready = true;
                }
            } else {
                telemetry.receive(kind, body, &status, &mut capture);
            }
        }

        if last_scene.elapsed() >= SCENE_INTERVAL {
            record(&mut capture, |cap| cap.history.publish());
            last_scene = Instant::now();
        }

        if idle {
            thread::sleep(Duration::from_millis(4));
        }
    };
    drop(connection);
    capture
        .and_then(|mut capture| capture.history.finish())
        .map_err(|error| format!("Simulator preview failed: {error}"))?;
    Ok(transfer.map_err(|error| format!("Recording is incomplete: {error}"))?)
}
