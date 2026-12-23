//! Non-blocking Unix-socket IPC bridge between `ozton-sim` and `ozton-hub`.

use std::io::{ErrorKind, Read, Write};

pub use ozton_sim_core::protocol::{
    CMD_CONTROLLER, CMD_COOL_MOTORS, CMD_LOAD_PARAMS, CMD_QUIT, CMD_RECHARGE_BATTERY,
    CMD_RESET_POSE, CMD_RESET_WORLD, CMD_SET_COMP, CMD_SET_FIDELITY, CMD_SET_SPEED, CMD_TOUCH,
    DISPLAY_LCD_HEIGHT, DISPLAY_WIDTH, HubCommand, MSG_DISPLAY, MSG_JOINTS, MSG_PIECES, MSG_SCORE,
    MSG_SERIAL, MSG_STATS, MSG_TRUTH, SimHardwareStats, TruthSnapshot, WireJoint, WirePiece,
    decode_command, encode_display_rgb565, encode_joints, encode_score, encode_stats,
};
use ozton_sim_core::{
    field::ScoreBreakdown,
    local_socket::UnixStream,
    protocol::{FrameDecoder, encode_frame_in},
};

pub struct IpcClient {
    stream: Option<UnixStream>,
    log_file: Option<std::fs::File>,
    stream_display: bool,
    stream_scene: bool,
    serial_buf: Vec<u8>,
    frames: FrameDecoder,
    tx_buf: Vec<u8>,
}

impl IpcClient {
    pub fn connect_from_env() -> Self {
        let stream = std::env::var_os("OZTON_SIM_SOCKET").and_then(|path| {
            let s = UnixStream::connect(&path).ok()?;
            let _ = s.set_nonblocking(true);
            Some(s)
        });
        let log_file = std::env::var("OZTON_SIM_LOG_FILE")
            .ok()
            .and_then(|path| std::fs::File::create(path).ok());
        Self {
            stream,
            log_file,
            stream_display: std::env::var("OZTON_SIM_DISPLAY").as_deref() != Ok("0"),
            stream_scene: std::env::var("OZTON_SIM_SCENE").as_deref() != Ok("0"),
            serial_buf: Vec::with_capacity(4096),
            frames: FrameDecoder::with_capacity(256),
            tx_buf: Vec::new(),
        }
    }

    pub fn streams_scene(&self) -> bool {
        self.stream_scene && self.stream.is_some()
    }

    pub fn streams_display(&self) -> bool {
        self.stream_display && self.streams_scene()
    }

    pub fn push_serial_byte(&mut self, b: u8) {
        self.serial_buf.push(b);
        if self.serial_buf.len() >= 1024 {
            self.flush_serial();
        }
    }

    pub fn push_serial_slice(&mut self, bytes: &[u8]) {
        self.serial_buf.extend_from_slice(bytes);
        if self.serial_buf.len() >= 1024 {
            self.flush_serial();
        }
    }

    pub fn flush_serial(&mut self) {
        if self.serial_buf.is_empty() {
            return;
        }
        let mut payload = core::mem::take(&mut self.serial_buf);
        if let Some(f) = &mut self.log_file {
            let _ = f.write_all(&payload);
            let _ = f.flush();
        }
        self.send_frame(MSG_SERIAL, &payload);
        payload.clear();
        self.serial_buf = payload;
    }

    pub fn send_ozlog(&mut self, bytes: &[u8]) {
        self.send_frame(ozton_sim_core::protocol::MSG_OZLOG, bytes);
    }

    pub fn send_truth(&mut self, snap: TruthSnapshot) {
        self.flush_serial();
        if self.stream.is_none() {
            return;
        }
        let payload = snap.encode();
        self.send_frame(MSG_TRUTH, &payload);
    }

    pub fn send_pieces(&mut self, pieces: &[WirePiece]) {
        if self.stream.is_none() {
            return;
        }
        let payload = WirePiece::encode_batch(pieces);
        self.send_frame(MSG_PIECES, &payload);
    }

    pub fn send_joints(&mut self, joints: &[WireJoint]) {
        if self.stream.is_none() {
            return;
        }
        let payload = encode_joints(joints);
        self.send_frame(MSG_JOINTS, &payload);
    }

    pub fn send_score(&mut self, score: &ScoreBreakdown) {
        if self.stream.is_none() {
            return;
        }
        let payload = encode_score(score);
        self.send_frame(MSG_SCORE, &payload);
    }

    pub fn send_stats(&mut self, stats: &SimHardwareStats) {
        if self.stream.is_none() {
            return;
        }
        let payload = encode_stats(stats);
        self.send_frame(MSG_STATS, &payload);
    }

    pub fn send_bodies(&mut self, physics: &ozton_sim_core::PhysicsWorld) {
        if self.streams_display()
            && let Ok(payload) = serde_json::to_vec(&physics.body_poses())
        {
            self.send_frame(ozton_sim_core::protocol::MSG_BODIES, &payload);
        }
    }

    pub fn send_display(&mut self, pixels_rgb565: &[u16]) {
        if self.stream.is_none() {
            return;
        }
        let payload = encode_display_rgb565(DISPLAY_WIDTH, DISPLAY_LCD_HEIGHT, pixels_rgb565);
        self.send_frame(MSG_DISPLAY, &payload);
    }

    fn send_frame(&mut self, kind: u8, payload: &[u8]) {
        let Some(stream) = &mut self.stream else {
            return;
        };
        encode_frame_in(&mut self.tx_buf, kind, payload);
        if write_all_best_effort(stream, &self.tx_buf).is_err() {
            self.stream = None;
        }
    }

    pub fn poll_commands(&mut self) -> Vec<HubCommand> {
        let mut out = Vec::new();
        let Some(stream) = &mut self.stream else {
            return out;
        };
        let mut tmp = [0u8; 256];
        loop {
            match stream.read(&mut tmp) {
                Ok(0) => {
                    self.stream = None;
                    out.push(HubCommand::Quit);
                    break;
                }
                Ok(n) => self.frames.push(&tmp[..n]),
                Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                Err(_) => {
                    self.stream = None;
                    break;
                }
            }
        }
        while let Some((kind, payload)) = self.frames.next_frame() {
            if let Some(cmd) = decode_command(kind, payload) {
                out.push(cmd);
            }
        }
        out
    }
}

fn write_all_best_effort(stream: &mut UnixStream, mut data: &[u8]) -> std::io::Result<()> {
    let mut retries = 0;
    while !data.is_empty() {
        match stream.write(data) {
            Ok(0) => return Err(std::io::Error::new(ErrorKind::WriteZero, "eof")),
            Ok(n) => data = &data[n..],
            Err(e) if e.kind() == ErrorKind::WouldBlock => {
                retries += 1;
                let max_retries = if super::clock::is_sprint() { 500 } else { 50 };
                if retries > max_retries {
                    // Never append a new header to an incomplete frame.
                    return Err(e);
                }
                super::clock::real_sleep_us(200);
            }
            Err(e) => return Err(e),
        }
    }
    Ok(())
}
