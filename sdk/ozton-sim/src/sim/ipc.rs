//! Non-blocking Unix-socket IPC bridge between `ozton-sim` and `ozton-hub`.

use std::{
    io::{ErrorKind, Read, Write},
    os::unix::net::UnixStream,
};

pub const MSG_SERIAL: u8 = 0x01;
pub const MSG_TRUTH: u8 = 0x02;
pub const MSG_PIECES: u8 = 0x03;

pub const CMD_SET_COMP: u8 = 0x10;
pub const CMD_TOUCH: u8 = 0x11;
pub const CMD_RESET_POSE: u8 = 0x12;
pub const CMD_QUIT: u8 = 0x13;
pub const CMD_SET_SPEED: u8 = 0x14;

pub enum HubCommand {
    SetCompetition(u32),
    Touch(i16, i16),
    ResetPose(f64, f64, f64),
    SetSpeed(super::clock::SimSpeed),
    Quit,
}

#[derive(Clone, Copy)]
pub struct TruthSnapshot {
    pub time_us: u64,
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub vx_mps: f64,
    pub vy_mps: f64,
    pub omega_radps: f64,
    pub slip_left_mps: f64,
    pub slip_right_mps: f64,
    pub colliding: bool,
    pub comp_status: u32,
    pub lift_deg: f64,
    pub pivot_deg: f64,
}

pub struct IpcClient {
    stream: Option<UnixStream>,
    log_file: Option<std::fs::File>,
    serial_buf: Vec<u8>,
    rx_buf: Vec<u8>,
}

impl IpcClient {
    pub fn connect_from_env() -> Self {
        let stream = std::env::var("OZTON_SIM_SOCKET").ok().and_then(|path| {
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
            serial_buf: Vec::with_capacity(4096),
            rx_buf: Vec::with_capacity(256),
        }
    }

    pub fn is_connected(&self) -> bool {
        self.stream.is_some()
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
        let payload = core::mem::take(&mut self.serial_buf);
        if let Some(f) = &mut self.log_file {
            let _ = f.write_all(&payload);
            let _ = f.flush();
        }
        self.send_frame(MSG_SERIAL, &payload);
        self.serial_buf.clear();
    }

    pub fn send_truth(&mut self, snap: TruthSnapshot) {
        self.flush_serial();
        let mut payload = [0u8; 90];
        payload[0..8].copy_from_slice(&snap.time_us.to_le_bytes());
        payload[8..16].copy_from_slice(&snap.x_m.to_le_bytes());
        payload[16..24].copy_from_slice(&snap.y_m.to_le_bytes());
        payload[24..32].copy_from_slice(&snap.heading_rad.to_le_bytes());
        payload[32..40].copy_from_slice(&snap.vx_mps.to_le_bytes());
        payload[40..48].copy_from_slice(&snap.vy_mps.to_le_bytes());
        payload[48..56].copy_from_slice(&snap.omega_radps.to_le_bytes());
        payload[56..64].copy_from_slice(&snap.slip_left_mps.to_le_bytes());
        payload[64..72].copy_from_slice(&snap.slip_right_mps.to_le_bytes());
        payload[72] = u8::from(snap.colliding);
        payload[73] = (snap.comp_status & 0xFF) as u8;
        payload[74..82].copy_from_slice(&snap.lift_deg.to_le_bytes());
        payload[82..90].copy_from_slice(&snap.pivot_deg.to_le_bytes());
        self.send_frame(MSG_TRUTH, &payload);
    }

    pub fn send_pieces(&mut self, pieces: &super::pieces::PieceWorld) {
        if self.stream.is_none() {
            return;
        }
        let count = pieces.bodies.len().min(u16::MAX as usize);
        let mut payload = Vec::with_capacity(2 + count * 32);
        payload.extend_from_slice(&(count as u16).to_le_bytes());
        for b in pieces.bodies.iter().take(count) {
            let kind_flags = (b.kind as u8) | if b.active { 0x80 } else { 0x00 };
            let moved_flag = u16::from(b.active && !b.static_body && b.displacement_m() > 0.015);
            payload.push(kind_flags);
            payload.push(b.variant);
            payload.extend_from_slice(&moved_flag.to_le_bytes());
            payload.extend_from_slice(&(b.x as f32).to_le_bytes());
            payload.extend_from_slice(&(b.y as f32).to_le_bytes());
            payload.extend_from_slice(&(b.z as f32).to_le_bytes());
            let q = b.quat_mq();
            for comp in q {
                payload.extend_from_slice(&comp.to_le_bytes());
            }
        }
        self.send_frame(MSG_PIECES, &payload);
    }

    fn send_frame(&mut self, kind: u8, payload: &[u8]) {
        let Some(stream) = &mut self.stream else {
            return;
        };
        let mut header = [0u8; 5];
        header[0] = kind;
        header[1..5].copy_from_slice(&(payload.len() as u32).to_le_bytes());
        if write_all_best_effort(stream, &header).is_err()
            || write_all_best_effort(stream, payload).is_err()
        {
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
                Ok(n) => self.rx_buf.extend_from_slice(&tmp[..n]),
                Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                Err(_) => {
                    self.stream = None;
                    break;
                }
            }
        }
        while self.rx_buf.len() >= 5 {
            let kind = self.rx_buf[0];
            let len = u32::from_le_bytes([
                self.rx_buf[1],
                self.rx_buf[2],
                self.rx_buf[3],
                self.rx_buf[4],
            ]) as usize;
            if self.rx_buf.len() < 5 + len {
                break;
            }
            let body = &self.rx_buf[5..5 + len];
            match kind {
                CMD_SET_COMP if body.len() >= 1 => {
                    out.push(HubCommand::SetCompetition(u32::from(body[0])));
                }
                CMD_TOUCH if body.len() >= 4 => {
                    let x = i16::from_le_bytes([body[0], body[1]]);
                    let y = i16::from_le_bytes([body[2], body[3]]);
                    out.push(HubCommand::Touch(x, y));
                }
                CMD_RESET_POSE if body.len() >= 24 => {
                    let x = f64::from_le_bytes(body[0..8].try_into().unwrap_or([0; 8]));
                    let y = f64::from_le_bytes(body[8..16].try_into().unwrap_or([0; 8]));
                    let h = f64::from_le_bytes(body[16..24].try_into().unwrap_or([0; 8]));
                    out.push(HubCommand::ResetPose(x, y, h));
                }
                CMD_SET_SPEED if !body.is_empty() => {
                    let speed = match body[0] {
                        1 => super::clock::SimSpeed::Sprint,
                        2 if body.len() >= 5 => {
                            let s = f32::from_le_bytes(body[1..5].try_into().unwrap_or([0; 4])) as f64;
                            if s.is_finite() && s > 0.0 {
                                super::clock::SimSpeed::Scaled(s)
                            } else {
                                super::clock::SimSpeed::Realtime
                            }
                        }
                        _ => super::clock::SimSpeed::Realtime,
                    };
                    out.push(HubCommand::SetSpeed(speed));
                }
                CMD_QUIT => out.push(HubCommand::Quit),
                _ => {}
            }
            self.rx_buf.drain(..5 + len);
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
                    return Ok(());
                }
                super::clock::real_sleep_us(200);
            }
            Err(e) => return Err(e),
        }
    }
    Ok(())
}
