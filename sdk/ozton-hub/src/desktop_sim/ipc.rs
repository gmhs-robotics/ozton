//! Unix-socket IPC receiver for `ozton-sim` truth telemetry and binary diagnostics frames.

use std::{
    collections::VecDeque,
    fs::{File, OpenOptions},
    io::{BufWriter, ErrorKind, Read, Write},
    os::unix::net::{UnixListener, UnixStream},
    path::{Path, PathBuf},
    sync::{mpsc, Arc, Mutex},
    thread,
    time::{Duration, Instant},
};

use ozton_diagnostics::wire::{self, transport::Receiver, Packet};

const MSG_SERIAL: u8 = 0x01;
const MSG_TRUTH: u8 = 0x02;
const MSG_PIECES: u8 = 0x03;

pub const CMD_SET_COMP: u8 = 0x10;
pub const CMD_QUIT: u8 = 0x13;
pub const CMD_SET_SPEED: u8 = 0x14;

const VIEW_INTERVAL: Duration = Duration::from_millis(25);
const VIEW_ROWS: usize = 16_000;
const MAX_TRAIL: usize = 4_000;

#[derive(Clone, Copy, Default)]
pub struct SimTruth {
    pub time_s: f64,
    pub x_m: f32,
    pub y_m: f32,
    pub heading_rad: f32,
    pub v_right_mps: f32,
    pub v_fwd_mps: f32,
    pub omega_radps: f32,
    pub slip_left_mps: f32,
    pub slip_right_mps: f32,
    pub colliding: bool,
    pub comp_status: u8,
    pub lift_deg: f32,
    pub pivot_deg: f32,
    pub received: bool,
}

#[derive(Clone, Copy, Default)]
pub struct SimPiece {
    pub is_cup: bool,
    pub variant: u8,
    pub active: bool,
    pub moved: bool,
    pub x_m: f32,
    pub y_m: f32,
    pub z_m: f32,
    pub q: [f32; 4],
}

#[derive(Default)]
pub struct SimView {
    pub rows: u64,
    pub bytes: u64,
    pub session: Arc<crate::log::Session>,
    pub report: serde_json::Value,
}

pub enum SimCommand {
    SetCompetition(u8),
    SetSpeed(super::SimSpeed),
    Quit,
}

pub struct IpcBridge {
    pub capture_path: PathBuf,
    pub truth: Arc<Mutex<SimTruth>>,
    pub trail: Arc<Mutex<Vec<[f32; 3]>>>,
    pub pieces: Arc<Mutex<Vec<SimPiece>>>,
    pub view: Arc<Mutex<Arc<SimView>>>,
    cmd_tx: mpsc::Sender<SimCommand>,
}

impl IpcBridge {
    pub fn bind(socket_path: PathBuf, capture_path: PathBuf) -> Result<Self, String> {
        let _ = std::fs::remove_file(&socket_path);
        let listener = UnixListener::bind(&socket_path)
            .map_err(|e| format!("Could not bind sim IPC socket: {e}"))?;
        let _ = listener.set_nonblocking(true);

        let truth = Arc::new(Mutex::new(SimTruth::default()));
        let trail = Arc::new(Mutex::new(Vec::with_capacity(512)));
        let pieces = Arc::new(Mutex::new(Vec::new()));
        let view = Arc::new(Mutex::new(Arc::new(SimView::default())));
        let (cmd_tx, cmd_rx) = mpsc::channel::<SimCommand>();

        let t_truth = Arc::clone(&truth);
        let t_trail = Arc::clone(&trail);
        let t_pieces = Arc::clone(&pieces);
        let t_view = Arc::clone(&view);
        let cap_path = capture_path.clone();
        let sock_cleanup = socket_path.clone();

        thread::spawn(move || {
            run_bridge(listener, cap_path, t_truth, t_trail, t_pieces, t_view, cmd_rx);
            let _ = std::fs::remove_file(&sock_cleanup);
        });

        Ok(Self {
            capture_path,
            truth,
            trail,
            pieces,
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
    truth: Arc<Mutex<SimTruth>>,
    trail: Arc<Mutex<Vec<[f32; 3]>>>,
    pieces: Arc<Mutex<Vec<SimPiece>>>,
    view: Arc<Mutex<Arc<SimView>>>,
    cmd_rx: mpsc::Receiver<SimCommand>,
) {
    // Wait up to 8s for child process to connect
    let wait_start = Instant::now();
    let mut stream = loop {
        match listener.accept() {
            Ok((s, _)) => {
                let _ = s.set_nonblocking(true);
                break s;
            }
            Err(e) if e.kind() == ErrorKind::WouldBlock => {
                if wait_start.elapsed() > Duration::from_secs(8)
                    || matches!(cmd_rx.try_recv(), Ok(SimCommand::Quit) | Err(mpsc::TryRecvError::Disconnected))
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
    let mut last_trail_pos: Option<[f32; 2]> = None;

    loop {
        // 1. Forward commands from UI to sim child
        loop {
            match cmd_rx.try_recv() {
                Ok(SimCommand::SetCompetition(flags)) => {
                    let _ = send_cmd(&mut stream, CMD_SET_COMP, &[flags]);
                }
                Ok(SimCommand::SetSpeed(speed)) => {
                    let payload = speed.wire_payload();
                    let _ = send_cmd(&mut stream, CMD_SET_SPEED, &payload);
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
        loop {
            match stream.read(&mut tmp) {
                Ok(0) => {
                    if let Some(cap) = &mut capture {
                        let _ = cap.finish();
                        if let Ok(mut v) = view.lock() {
                            *v = Arc::new(cap.snapshot());
                        }
                    }
                    return;
                }
                Ok(n) => {
                    rx_buf.extend_from_slice(&tmp[..n]);
                    got_data = true;
                }
                Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                Err(_) => return,
            }
        }

        // 3. Parse complete frames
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
                        let _ = cap.push(body);
                    }
                }
                MSG_TRUTH if body.len() >= 90 => {
                    let snap = decode_truth(body);
                    if let Ok(mut t) = truth.lock() {
                        *t = snap;
                    }
                    let pt = [snap.x_m, snap.y_m];
                    let moved = last_trail_pos.map_or(true, |[px, py]| {
                        (pt[0] - px).hypot(pt[1] - py) >= 0.012
                    });
                    if moved {
                        last_trail_pos = Some(pt);
                        if let Ok(mut tr) = trail.lock() {
                            if tr.len() >= MAX_TRAIL {
                                tr.remove(0);
                            }
                            tr.push([snap.x_m, snap.y_m, snap.heading_rad]);
                        }
                    }
                }
                MSG_PIECES if body.len() >= 2 => {
                    let decoded = decode_pieces(body);
                    if let Ok(mut ps) = pieces.lock() {
                        *ps = decoded;
                    }
                }
                _ => {}
            }
            rx_buf.drain(..5 + len);
        }

        // 4. Periodically publish decoded telemetry view to UI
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
    let mut hdr = [0u8; 5];
    hdr[0] = kind;
    hdr[1..5].copy_from_slice(&(body.len() as u32).to_le_bytes());
    stream.write_all(&hdr)?;
    stream.write_all(body)?;
    Ok(())
}

fn decode_truth(b: &[u8]) -> SimTruth {
    let f64_at = |i: usize| f64::from_le_bytes(b[i..i + 8].try_into().unwrap_or([0; 8]));
    let time_us = u64::from_le_bytes(b[0..8].try_into().unwrap_or([0; 8]));
    SimTruth {
        time_s: time_us as f64 * 1e-6,
        x_m: f64_at(8) as f32,
        y_m: f64_at(16) as f32,
        heading_rad: f64_at(24) as f32,
        v_right_mps: f64_at(32) as f32,
        v_fwd_mps: f64_at(40) as f32,
        omega_radps: f64_at(48) as f32,
        slip_left_mps: f64_at(56) as f32,
        slip_right_mps: f64_at(64) as f32,
        colliding: b[72] != 0,
        comp_status: b[73],
        lift_deg: f64_at(74) as f32,
        pivot_deg: f64_at(82) as f32,
        received: true,
    }
}

fn decode_pieces(b: &[u8]) -> Vec<SimPiece> {
    let count = u16::from_le_bytes([b[0], b[1]]) as usize;
    let avail = (b.len().saturating_sub(2)) / 32;
    let n = count.min(avail);
    let mut out = Vec::with_capacity(n);
    let f32_at = |slice: &[u8], i: usize| {
        f32::from_le_bytes(slice[i..i + 4].try_into().unwrap_or([0; 4]))
    };
    for idx in 0..n {
        let rec = &b[2 + idx * 32..2 + (idx + 1) * 32];
        let kind_flags = rec[0];
        let active = (kind_flags & 0x80) != 0;
        let is_cup = (kind_flags & 0x7F) == 1;
        let variant = rec[1];
        let moved = u16::from_le_bytes([rec[2], rec[3]]) != 0;
        out.push(SimPiece {
            is_cup,
            variant,
            active,
            moved,
            x_m: f32_at(rec, 4),
            y_m: f32_at(rec, 8),
            z_m: f32_at(rec, 12),
            q: [
                f32_at(rec, 16),
                f32_at(rec, 20),
                f32_at(rec, 24),
                f32_at(rec, 28),
            ],
        });
    }
    out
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
        file.write_all(wire::FILE_HEADER)?;
        file.flush()?;
        Ok(Self {
            receiver: Receiver::default(),
            file,
            rows: VecDeque::new(),
            registration: None,
            path_reference: Vec::new(),
            total: 0,
            bytes: wire::FILE_HEADER.len() as u64,
        })
    }

    fn push(&mut self, data: &[u8]) -> std::io::Result<()> {
        let mut err = Ok(());
        let file = &mut self.file;
        let rows = &mut self.rows;
        let reg = &mut self.registration;
        let path_ref = &mut self.path_reference;
        let total = &mut self.total;
        let bytes = &mut self.bytes;
        self.receiver.push(data, |packet: Packet| {
            if err.is_ok() {
                err = file.write_all(packet.bytes());
                if err.is_ok() {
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
                    if matches!(row.kind.as_str(), "PATH_PLAN" | "PATH_SAMPLE")
                        && path_ref.len() < 256
                    {
                        path_ref.push(row.clone());
                    }
                    if rows.len() == VIEW_ROWS {
                        rows.pop_front();
                    }
                    rows.push_back(row);
                }
            }
        });
        err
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
        let report = ozton_analysis::analysis::summary(&session);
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
