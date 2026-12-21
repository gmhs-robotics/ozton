//! Unix-socket IPC receiver for `ozton-sim` telemetry, converting all simulator
//! events (`ROBOT_POSE`, `SIM_PIECES`, `JOINT_POSITION`, `SIM_SCORE`) and robot
//! `MSG_SERIAL` diagnostics into ONE unified binary `.log` stream and `Session`.

use std::{
    collections::VecDeque,
    fs::{File, OpenOptions},
    io::{BufWriter, ErrorKind, Read, Write},
    os::unix::net::{UnixListener, UnixStream},
    path::{Path, PathBuf},
    sync::{Arc, Mutex, mpsc},
    thread,
    time::{Duration, Instant},
};

use ozton_diagnostics::wire::{Decoder, Packet, transport::Receiver};
use ozton_sim_core::{
    PhysicsParams,
    protocol::{
        CMD_CONTROLLER, CMD_LOAD_PARAMS, CMD_QUIT, CMD_RESET_POSE, CMD_RESET_WORLD, CMD_SET_COMP,
        CMD_SET_SPEED, CMD_TOUCH, ControllerInput, MSG_BODIES, MSG_DISPLAY, MSG_JOINTS, MSG_PIECES,
        MSG_SCORE, MSG_SERIAL, MSG_TRUTH, SimSpeed, TruthSnapshot, WirePiece, decode_joints,
        decode_score, encode_frame,
    },
};

const VIEW_INTERVAL: Duration = Duration::from_millis(25);
const VIEW_ROWS: usize = 120_000;

/// Lightweight live status snapshot for the Simulation toolbar & driver-input gate.
/// All telemetry (pose, velocity, joints, pieces, score) lives in the unified `Session`.
#[derive(Clone, Copy, Default)]
pub struct SimStatus {
    pub time_s: f64,
    pub colliding: bool,
    pub comp_status: u32,
    pub received: bool,
}

impl From<&TruthSnapshot> for SimStatus {
    fn from(s: &TruthSnapshot) -> Self {
        Self {
            time_s: s.time_us as f64 * 1e-6,
            colliding: s.colliding,
            comp_status: s.comp_status,
            received: true,
        }
    }
}

#[derive(Default)]
pub struct SimView {
    pub rows: u64,
    pub bytes: u64,
    pub session: Arc<crate::log::Session>,
    pub report: Arc<serde_json::Value>,
}

pub enum SimCommand {
    SetCompetition(u32),
    Touch(i16, i16),
    ResetPose(f64, f64, f64),
    SetSpeed(SimSpeed),
    Controller(ControllerInput),
    LoadParams(Box<PhysicsParams>),
    ResetWorld,
    Quit,
}

pub struct IpcBridge {
    pub capture_path: PathBuf,
    pub status: Arc<Mutex<SimStatus>>,
    pub view: Arc<Mutex<Arc<SimView>>>,
    cmd_tx: mpsc::Sender<SimCommand>,
}

impl IpcBridge {
    pub fn bind(socket_path: PathBuf, capture_path: PathBuf) -> Result<Self, String> {
        let _ = std::fs::remove_file(&socket_path);
        let listener = UnixListener::bind(&socket_path)
            .map_err(|e| format!("Could not bind sim IPC socket: {e}"))?;
        let _ = listener.set_nonblocking(true);

        let status = Arc::new(Mutex::new(SimStatus::default()));
        let view = Arc::new(Mutex::new(Arc::new(SimView::default())));
        let (cmd_tx, cmd_rx) = mpsc::channel::<SimCommand>();

        let t_status = Arc::clone(&status);
        let t_view = Arc::clone(&view);
        let cap_path = capture_path.clone();
        let sock_cleanup = socket_path.clone();

        thread::spawn(move || {
            run_bridge(listener, cap_path, t_status, t_view, cmd_rx);
            let _ = std::fs::remove_file(&sock_cleanup);
        });

        Ok(Self {
            capture_path,
            status,
            view,
            cmd_tx,
        })
    }

    pub fn send(&self, cmd: SimCommand) {
        let _ = self.cmd_tx.send(cmd);
    }
}

fn run_bridge(
    listener: UnixListener,
    capture_path: PathBuf,
    status: Arc<Mutex<SimStatus>>,
    view: Arc<Mutex<Arc<SimView>>>,
    cmd_rx: mpsc::Receiver<SimCommand>,
) {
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
                    return;
                }
                thread::sleep(Duration::from_millis(10));
            }
            Err(_) => return,
        }
    };

    let mut capture = Capture::open(&capture_path).ok();
    let mut rx_buf = Vec::<u8>::with_capacity(16_384);
    let mut tmp = [0u8; 4096];
    let mut last_view = Instant::now();
    let mut last_time_us: u64 = 0;
    let mut last_pieces_log_us: u64 = 0;
    let mut wire_buf = Vec::<u8>::with_capacity(4096);
    let mut snapshots = crate::sim_events::SnapshotEncoder::default();

    loop {
        // 1. Forward commands from UI to sim child
        loop {
            match cmd_rx.try_recv() {
                Ok(SimCommand::SetCompetition(flags)) => {
                    let _ = send_cmd(&mut stream, CMD_SET_COMP, &[(flags & 0xFF) as u8]);
                }
                Ok(SimCommand::Touch(x, y)) => {
                    let [xl, xh] = x.to_le_bytes();
                    let [yl, yh] = y.to_le_bytes();
                    let _ = send_cmd(&mut stream, CMD_TOUCH, &[xl, xh, yl, yh]);
                }
                Ok(SimCommand::ResetPose(x, y, h)) => {
                    let mut payload = [0u8; 24];
                    payload[0..8].copy_from_slice(&x.to_le_bytes());
                    payload[8..16].copy_from_slice(&y.to_le_bytes());
                    payload[16..24].copy_from_slice(&h.to_le_bytes());
                    let _ = send_cmd(&mut stream, CMD_RESET_POSE, &payload);
                }
                Ok(SimCommand::SetSpeed(speed)) => {
                    let _ = send_cmd(&mut stream, CMD_SET_SPEED, &speed.encode());
                }
                Ok(SimCommand::Controller(input)) => {
                    let _ = send_cmd(&mut stream, CMD_CONTROLLER, &input.encode());
                }
                Ok(SimCommand::LoadParams(params)) => {
                    if let Ok(json) = serde_json::to_vec(&params) {
                        let _ = send_cmd(&mut stream, CMD_LOAD_PARAMS, &json);
                    }
                }
                Ok(SimCommand::ResetWorld) => {
                    let _ = send_cmd(&mut stream, CMD_RESET_WORLD, &[]);
                }
                Ok(SimCommand::Quit) | Err(mpsc::TryRecvError::Disconnected) => {
                    let _ = send_cmd(&mut stream, CMD_QUIT, &[]);
                    if let Some(cap) = &mut capture {
                        let _ = cap.finish();
                        if let Ok(mut v) = view.lock() {
                            *v = Arc::new(cap.snapshot());
                        }
                    }
                    return;
                }
                Err(mpsc::TryRecvError::Empty) => break,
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
                    rx_buf.extend_from_slice(&tmp[..n]);
                    got_data = true;
                }
                Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                Err(_) => return,
            }
        }

        // 3. Parse complete IPC frames and write every event into the unified binary `.log` stream
        while rx_buf.len() >= 5 {
            let kind = rx_buf[0];
            let len = u32::from_le_bytes([rx_buf[1], rx_buf[2], rx_buf[3], rx_buf[4]]) as usize;
            if rx_buf.len() < 5 + len {
                break;
            }
            let body = &rx_buf[5..5 + len];
            match kind {
                MSG_SERIAL => {
                    if let Some(cap) = &mut capture {
                        let _ = cap.push_transport(body);
                    }
                }
                MSG_TRUTH => {
                    if let Some(snap) = TruthSnapshot::decode(body) {
                        last_time_us = snap.time_us;
                        if let Ok(mut st) = status.lock() {
                            *st = SimStatus::from(&snap);
                        }
                        if let Some(cap) = &mut capture {
                            if snapshots.encode(&mut wire_buf, &snap).is_ok()
                                && !wire_buf.is_empty()
                            {
                                let _ = cap.push_raw_frame(&wire_buf);
                            }
                        }
                    }
                }
                MSG_PIECES => {
                    let wire_pieces = WirePiece::decode_batch(body);
                    if let Some(cap) = &mut capture {
                        if last_pieces_log_us == 0
                            || last_time_us.saturating_sub(last_pieces_log_us) >= 65_000
                        {
                            last_pieces_log_us = last_time_us;
                            if crate::sim_events::encode_pieces_frame(
                                &mut wire_buf,
                                last_time_us,
                                &wire_pieces,
                            )
                            .is_ok()
                                && !wire_buf.is_empty()
                            {
                                let _ = cap.push_raw_frame(&wire_buf);
                            }
                        }
                    }
                }
                MSG_JOINTS => {
                    let decoded = decode_joints(body);
                    if let Some(cap) = &mut capture {
                        if crate::sim_events::encode_joints_frame(
                            &mut wire_buf,
                            last_time_us,
                            &decoded,
                        )
                        .is_ok()
                            && !wire_buf.is_empty()
                        {
                            let _ = cap.push_raw_frame(&wire_buf);
                        }
                    }
                }
                MSG_BODIES => {
                    if let Some(cap) = &mut capture {
                        if crate::sim_events::encode_chunked_frame(
                            &mut wire_buf,
                            crate::sim_events::KIND_SIM_BODIES,
                            last_time_us,
                            body,
                        )
                        .is_ok()
                        {
                            let _ = cap.push_raw_frame(&wire_buf);
                        }
                    }
                }
                MSG_DISPLAY => {
                    if let Some(cap) = &mut capture {
                        if crate::sim_events::encode_display_frames(
                            &mut wire_buf,
                            last_time_us,
                            body,
                        )
                        .is_ok()
                        {
                            let _ = cap.push_raw_frame(&wire_buf);
                        }
                    }
                }
                MSG_SCORE => {
                    if let Some(decoded) = decode_score(body) {
                        if let Some(cap) = &mut capture {
                            if crate::sim_events::encode_score_frame(
                                &mut wire_buf,
                                last_time_us,
                                &decoded,
                            )
                            .is_ok()
                                && !wire_buf.is_empty()
                            {
                                let _ = cap.push_raw_frame(&wire_buf);
                            }
                        }
                    }
                }
                _ => {}
            }
            rx_buf.drain(..5 + len);
        }

        // A final read may return data and then EOF in the same drain.
        if eof {
            if let Some(cap) = &mut capture {
                let _ = cap.finish();
                if let Ok(mut v) = view.lock() {
                    *v = Arc::new(cap.snapshot());
                }
            }
            return;
        }

        // 4. Periodically publish decoded unified telemetry Session to UI
        if last_view.elapsed() >= VIEW_INTERVAL {
            if let Some(cap) = &mut capture {
                let _ = cap.file.flush();
                let next = Arc::new(cap.snapshot());
                if let Ok(mut v) = view.lock() {
                    *v = next;
                }
            }
            last_view = Instant::now();
        }

        if !got_data {
            thread::sleep(Duration::from_millis(4));
        }
    }
}

fn send_cmd(stream: &mut UnixStream, kind: u8, body: &[u8]) -> std::io::Result<()> {
    let frame = encode_frame(kind, body);
    stream.write_all(&frame)
}

struct Capture {
    receiver: Receiver,
    file: BufWriter<File>,
    rows: VecDeque<crate::log::Row>,
    registration: Option<crate::log::Row>,
    path_reference: Vec<crate::log::Row>,
    total: usize,
    bytes: u64,
}

impl Capture {
    fn open(path: &Path) -> std::io::Result<Self> {
        let mut file = BufWriter::new(
            OpenOptions::new()
                .write(true)
                .create(true)
                .truncate(true)
                .open(path)?,
        );
        let bytes = ozton_sim_opt::recording::write_header(&mut file)? as u64;
        file.flush()?;
        Ok(Self {
            receiver: Receiver::default(),
            file,
            rows: VecDeque::new(),
            registration: None,
            path_reference: Vec::new(),
            total: 0,
            bytes,
        })
    }

    fn record_packet(
        file: &mut BufWriter<File>,
        rows: &mut VecDeque<crate::log::Row>,
        reg: &mut Option<crate::log::Row>,
        path_ref: &mut Vec<crate::log::Row>,
        total: &mut usize,
        bytes: &mut u64,
        packet: Packet,
    ) -> std::io::Result<()> {
        file.write_all(packet.bytes())?;
        *bytes += packet.bytes().len() as u64;
        *total += 1;
        let row = crate::log::Row::from_packet(&packet, *total);
        if row.kind == "LOCALIZATION_REGISTER" {
            *reg = Some(row.clone());
            path_ref.retain(|r| r.kind == "DISTANCE_PACKET");
        }
        if row.kind == "PATH_PLAN" {
            path_ref.retain(|r| r.kind == "DISTANCE_PACKET");
        }
        if row.kind == "DISTANCE_PACKET" {
            let stream = row.identity();
            if !path_ref.iter().any(|r| r.identity() == stream) && path_ref.len() < 280 {
                path_ref.push(row.clone());
            }
        }
        if matches!(row.kind.as_str(), "PATH_PLAN" | "PATH_SAMPLE") && path_ref.len() < 256 {
            path_ref.push(row.clone());
        }
        if rows.len() == VIEW_ROWS {
            rows.pop_front();
        }
        rows.push_back(row);
        Ok(())
    }

    fn push_transport(&mut self, data: &[u8]) -> std::io::Result<()> {
        let mut err = Ok(());
        let file = &mut self.file;
        let rows = &mut self.rows;
        let reg = &mut self.registration;
        let path_ref = &mut self.path_reference;
        let total = &mut self.total;
        let bytes = &mut self.bytes;
        self.receiver.push(data, |packet: Packet| {
            if err.is_ok() {
                err = Self::record_packet(file, rows, reg, path_ref, total, bytes, packet);
            }
        });
        err
    }

    fn push_raw_frame(&mut self, frame: &[u8]) -> std::io::Result<()> {
        let mut decoder = Decoder::default();
        decoder.push(frame);
        while let Some(packet) = decoder.next() {
            Self::record_packet(
                &mut self.file,
                &mut self.rows,
                &mut self.registration,
                &mut self.path_reference,
                &mut self.total,
                &mut self.bytes,
                packet,
            )?;
        }
        Ok(())
    }

    fn snapshot(&self) -> SimView {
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
        let session = Arc::new(crate::log::Session::from_rows(
            rows,
            self.receiver.rejected as usize,
        ));
        let report = Arc::new(ozton_analysis::analysis::summary(&session));
        SimView {
            rows: self.total as u64,
            bytes: self.bytes,
            session,
            report,
        }
    }

    fn finish(&mut self) -> std::io::Result<()> {
        self.file.flush()?;
        self.file.get_ref().sync_data()
    }
}

#[cfg(test)]
mod tests {
    use ozton_sim_core::{
        MatchMode, ScoreBreakdown,
        protocol::{WireJoint, encode_joints, encode_score},
    };

    use super::*;

    #[test]
    fn capture_drains_final_frame_before_eof() {
        let dir = tempfile::tempdir().unwrap();
        let socket = dir.path().join("sim.sock");
        let listener = UnixListener::bind(&socket).unwrap();
        let mut client = UnixStream::connect(&socket).unwrap();
        let snap = TruthSnapshot {
            time_us: 123_000,
            ..Default::default()
        };
        client
            .write_all(&encode_frame(MSG_TRUTH, &snap.encode()))
            .unwrap();
        drop(client);
        let (_tx, rx) = mpsc::channel();
        let view = Arc::new(Mutex::new(Arc::new(SimView::default())));
        run_bridge(
            listener,
            dir.path().join("run.log"),
            Default::default(),
            view.clone(),
            rx,
        );
        assert_eq!(view.lock().unwrap().rows, 2);
    }

    #[test]
    fn capture_records_sim_events_into_unified_session_and_log() {
        let dir = std::env::temp_dir().join(format!("ozton-hub-ipc-test-{}", std::process::id()));
        let _ = std::fs::create_dir_all(&dir);
        let path = dir.join("sim_capture.log");

        let mut snap = TruthSnapshot {
            time_us: 2_500_000,
            x_m: 1.2,
            y_m: -0.4,
            heading_rad: 0.75,
            z_m: 0.03,
            pitch_rad: 0.05,
            roll_rad: -0.02,
            battery_v: 12.6,
            battery_current_a: 4.5,
            pneumatic_psi: 88.0,
            comp_status: 0x0f,
            ..TruthSnapshot::default()
        };
        let status = SimStatus::from(&snap);
        assert!(status.received);
        assert!((status.time_s - 2.5).abs() < 1e-6);

        let joints = decode_joints(&encode_joints(&[WireJoint {
            id: "lift_joint".into(),
            position: 0.25,
            velocity: 0.1,
            is_prismatic: true,
        }]));
        let mut score = ScoreBreakdown::default();
        score.field_id = "override_match".into();
        score.mode = MatchMode::HeadToHead;
        score.red_score = 35;
        let decoded_score = decode_score(&encode_score(&score)).unwrap();

        let mut cap = Capture::open(&path).unwrap();
        let mut buf = Vec::new();
        let mut snapshots = crate::sim_events::SnapshotEncoder::default();
        snapshots.encode(&mut buf, &snap).unwrap();
        cap.push_raw_frame(&buf).unwrap();
        snap.time_us += 10_000;
        snapshots.encode(&mut buf, &snap).unwrap();
        cap.push_raw_frame(&buf).unwrap();
        snap.time_us += 10_000;
        snap.comp_status = 0x0e;
        snapshots.encode(&mut buf, &snap).unwrap();
        cap.push_raw_frame(&buf).unwrap();
        crate::sim_events::encode_joints_frame(&mut buf, snap.time_us, &joints).unwrap();
        cap.push_raw_frame(&buf).unwrap();
        crate::sim_events::encode_score_frame(&mut buf, snap.time_us, &decoded_score).unwrap();
        cap.push_raw_frame(&buf).unwrap();
        cap.finish().unwrap();

        let view = cap.snapshot();
        assert_eq!(view.rows, 7);
        let tr = crate::sim_events::sim_truth_at(&view.session, 0.0).unwrap();
        assert!((tr.pose.x - 1.2).abs() < 1e-4);
        assert_eq!(
            crate::sim_events::sim_score_at(&view.session, 0.02)
                .unwrap()
                .red_score,
            35
        );

        // Reloading the exact file via Replay's `log::read` must yield identical state
        let replayed = crate::log::read(&path).unwrap();
        assert_eq!(replayed.len(), 1);
        let replay = &replayed[0];
        let tr2 = crate::sim_events::sim_truth_at(replay, 0.0).unwrap();
        assert!((tr2.pose.x - 1.2).abs() < 1e-4);
        let stream = replay.competition_stream();
        assert_eq!(replay.streams[stream].len(), 2);
        assert_eq!(replay.latest(stream, 0.0).unwrap().text("mode"), "disabled");
        assert_eq!(replay.latest(stream, 0.02).unwrap().text("mode"), "autonomous");
        let _ = std::fs::remove_dir_all(&dir);
    }
}
