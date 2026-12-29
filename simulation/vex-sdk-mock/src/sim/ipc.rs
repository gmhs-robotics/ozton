//! Non-blocking Unix-socket IPC bridge between `ozton-sim` and `ozton-hub`.

use std::io::{ErrorKind, Read, Seek, Write};

pub use ozton_simulator::protocol::{
    CMD_CONTROLLER, CMD_COOL_MOTORS, CMD_LOAD_PARAMS, CMD_QUIT, CMD_RECHARGE_BATTERY,
    CMD_RESET_POSE, CMD_RESET_WORLD, CMD_SET_COMP, CMD_SET_FIDELITY, CMD_SET_SPEED, CMD_TOUCH,
    DISPLAY_LCD_HEIGHT, DISPLAY_WIDTH, HubCommand, MSG_DISPLAY, MSG_JOINTS, MSG_PIECES, MSG_SCORE,
    MSG_SERIAL, MSG_STATS, MSG_TRUTH, SimHardwareStats, TruthSnapshot, WireJoint, WirePiece,
    decode_command, encode_display_rgb565, encode_joints, encode_score, encode_stats,
};
use ozton_simulator::{
    field::ScoreRecord,
    local_socket::UnixStream,
    protocol::{FrameDecoder, encode_frame_in},
};

pub struct IpcClient {
    stream: Option<UnixStream>,
    failure: Option<std::io::Error>,
    stdout: Option<std::fs::File>,
    stdout_offset: u64,
    log_file: Option<std::fs::File>,
    stream_display: bool,
    stream_scene: bool,
    serial_buf: Vec<u8>,
    frames: FrameDecoder,
    tx_buf: Vec<u8>,
}

impl IpcClient {
    pub(super) fn announce_behavior_draft(&mut self) {
        self.send_frame(ozton_simulator::protocol::MSG_BEHAVIOR_DRAFT_READY, &[]);
    }

    /// Keep the socket alive while the scheduler releases the world lock.
    #[cfg(target_os = "linux")]
    pub(crate) fn command_socket(&self) -> std::io::Result<Option<UnixStream>> {
        self.stream.as_ref().map(UnixStream::try_clone).transpose()
    }

    pub fn connect() -> Self {
        let stream = super::launch::settings()
            .get("OZTON_SIM_SOCKET")
            .and_then(|path| {
                let s = UnixStream::connect(path).ok()?;
                let _ = s.set_nonblocking(true);
                Some(s)
            });
        let log_file = super::launch::settings()
            .get("OZTON_SIM_LOG_FILE")
            .and_then(|path| std::fs::File::create(path).ok());
        let stdout = stream.as_ref().and_then(|_| robot_stdout().ok());
        Self {
            stream,
            failure: None,
            stdout,
            stdout_offset: 0,
            log_file,
            stream_display: super::launch::settings().get("OZTON_SIM_DISPLAY") != Some("0"),
            stream_scene: super::launch::settings().get("OZTON_SIM_SCENE") != Some("0"),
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

    fn flush_output(&mut self) {
        self.flush_serial();
        self.publish_stdout();
    }

    pub(crate) fn finish(&mut self) -> std::io::Result<()> {
        self.flush_output();
        if let Some(error) = self.failure.take() {
            return Err(error);
        }
        // The world lives in a static. Process exit skips its destructors and
        // Winsock can reset the connection before the host reads the last frame.
        if let Some(stream) = self.stream.take() {
            ozton_simulator::local_socket::finish_telemetry(stream)?;
        }
        Ok(())
    }

    fn publish_stdout(&mut self) {
        if let Some(offset) = self
            .stdout
            .as_mut()
            .and_then(|file| file.stream_position().ok())
            && offset != self.stdout_offset
        {
            self.stdout_offset = offset;
            self.send_frame(ozton_simulator::protocol::MSG_STDOUT, &offset.to_le_bytes());
        }
    }

    pub fn send_truth(&mut self, snap: TruthSnapshot) {
        self.flush_output();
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

    pub fn send_score(&mut self, score: &ScoreRecord) {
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

    pub fn send_live_scene(
        &mut self,
        physics: &ozton_simulator::PhysicsWorld,
        truth: TruthSnapshot,
    ) {
        use ozton_simulator::protocol::{LiveScene, MSG_LIVE_SCENE};
        let payload = LiveScene::encode(truth, &physics.wire_pieces(), &physics.body_poses());
        self.send_frame(MSG_LIVE_SCENE, &payload.unwrap_or_default());
    }

    pub fn send_bodies(&mut self, physics: &ozton_simulator::PhysicsWorld) {
        if self.streams_display()
            && let Ok(payload) = serde_json::to_vec(&physics.body_poses())
        {
            self.send_frame(ozton_simulator::protocol::MSG_BODIES, &payload);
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
        if let Err(error) = write_frame(stream, &self.tx_buf) {
            self.failure = Some(error);
            self.stream = None;
        }
    }

    pub fn poll_commands(&mut self) -> Vec<HubCommand> {
        let mut out = Vec::new();
        let Some(stream) = &mut self.stream else {
            if self.failure.is_some() {
                out.push(HubCommand::Quit);
            }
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
                Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                Err(error) => {
                    self.failure = Some(error);
                    self.stream = None;
                    out.push(HubCommand::Quit);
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

fn write_frame(stream: &mut UnixStream, mut data: &[u8]) -> std::io::Result<()> {
    while !data.is_empty() {
        match stream.write(data) {
            Ok(0) => return Err(std::io::Error::new(ErrorKind::WriteZero, "eof")),
            Ok(n) => data = &data[n..],
            Err(e) if e.kind() == ErrorKind::Interrupted => continue,
            Err(e) if e.kind() == ErrorKind::WouldBlock => {
                // Let the kernel wake us when the host drains the socket. Bound
                // stalls by the same grace period the Hub allows for stopping.
                stream.set_write_timeout(Some(ozton_simulator::local_socket::STOP_GRACE))?;
                stream.set_nonblocking(false)?;
                let written = stream.write_all(data);
                stream.set_nonblocking(true)?;
                return written;
            }
            Err(e) => return Err(e),
        }
    }
    Ok(())
}

fn robot_stdout() -> std::io::Result<std::fs::File> {
    #[cfg(unix)]
    {
        use std::os::fd::AsFd;
        std::io::stdout()
            .as_fd()
            .try_clone_to_owned()
            .map(Into::into)
    }
    #[cfg(windows)]
    {
        use std::os::windows::io::AsHandle;
        std::io::stdout()
            .as_handle()
            .try_clone_to_owned()
            .map(Into::into)
    }
}
