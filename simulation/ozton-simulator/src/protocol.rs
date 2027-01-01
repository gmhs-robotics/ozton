//! Shared binary IPC protocol between `ozton-sim` and `ozton-hub` / `ozton-mcp` / `ozton-simulation-runner`.

use std::{collections::BTreeMap, io};

pub use ozton_log::{
    FieldObject as WirePiece,
    competition::{COMP_AUTONOMOUS, COMP_CONNECTED, COMP_DISABLED, COMP_SYSTEM_FIELD},
    display::{decode_display_rgba, encode_display_rgb565, rgb565_to_rgba8, rgb888_to_rgb565},
    observation::{BodyPose, ScreenPlane, TreadPatch},
};
use serde::{Deserialize, Serialize};

use crate::{
    recording::{BODY_POSES, FIELD_OBJECTS, PHYSICS_STREAM, encode_truth_frame, receive},
    spec::SimFidelity,
};

const HEADER_LEN: usize = 5;

pub const MSG_SERIAL: u8 = 0x01;
pub const MSG_LIVE_SCENE: u8 = 0x0b;
pub const MSG_BEHAVIOR_DRAFT_READY: u8 = 0x0c;
/// One complete group of native physics records, independent of partial firmware output.
pub const MSG_OBSERVATIONS: u8 = 0x0d;

pub const DISPLAY_WIDTH: u16 = 480;
/// Height of the firmware drawing area.
pub const DISPLAY_HEIGHT: u16 = 240;
pub const DISPLAY_HEADER_HEIGHT: u16 = 32;
pub const DISPLAY_LCD_HEIGHT: u16 = DISPLAY_HEIGHT + DISPLAY_HEADER_HEIGHT;

pub const CMD_SET_COMP: u8 = 0x10;
pub const CMD_TOUCH: u8 = 0x11;
pub const CMD_RESET_POSE: u8 = 0x12;
pub const CMD_QUIT: u8 = 0x13;
pub const CMD_SET_SPEED: u8 = 0x14;
pub const CMD_CONTROLLER: u8 = 0x15;
pub const CMD_RESET_WORLD: u8 = 0x17;
pub const CMD_RECHARGE_BATTERY: u8 = 0x18;
pub const CMD_COOL_MOTORS: u8 = 0x19;
pub const CMD_SET_FIDELITY: u8 = 0x1A;
pub const CMD_GAME_ACTION: u8 = 0x1B;
pub const CMD_SAMPLE_SCENE: u8 = 0x1C;
pub const CMD_LOAD_BEHAVIORS: u8 = 0x1D;
pub const CMD_PIECE_DRAG: u8 = 0x1E;
pub const CMD_RUN_MATCH: u8 = 0x1F;
pub const CMD_USB_WRITE: u8 = 0x20;

pub fn encode_frame(kind: u8, payload: &[u8]) -> Vec<u8> {
    let mut frame = Vec::new();
    encode_frame_in(&mut frame, kind, payload);
    frame
}

/// Replace a reusable buffer with one frame in the simulator IPC format.
pub fn encode_frame_in(frame: &mut Vec<u8>, kind: u8, payload: &[u8]) {
    let len = u32::try_from(payload.len()).expect("simulator IPC frame exceeds the wire length");
    frame.clear();
    frame.reserve(HEADER_LEN + payload.len());
    frame.push(kind);
    frame.extend_from_slice(&len.to_le_bytes());
    frame.extend_from_slice(payload);
}

/// Parse frames across socket reads, retaining any incomplete frame between reads.
pub struct FrameDecoder {
    bytes: Vec<u8>,
    consumed: usize,
}

impl FrameDecoder {
    pub fn with_capacity(capacity: usize) -> Self {
        Self {
            bytes: Vec::with_capacity(capacity),
            consumed: 0,
        }
    }

    pub fn push(&mut self, bytes: &[u8]) {
        if self.consumed != 0 {
            let remaining = self.bytes.len() - self.consumed;
            if remaining != 0 {
                self.bytes.copy_within(self.consumed.., 0);
            }
            self.bytes.truncate(remaining);
            self.consumed = 0;
        }
        self.bytes.extend_from_slice(bytes);
    }

    /// Read only on the observation side. Launch commands can include much larger CAD.
    pub fn next_telemetry(&mut self) -> io::Result<Option<(u8, &[u8])>> {
        const MAX_GROUP: u32 = 48 * 1024 * 1024;
        if let Some(header) = self.bytes[self.consumed..].get(..HEADER_LEN)
            && u32::from_le_bytes(header[1..].try_into().unwrap()) > MAX_GROUP
        {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "oversized simulator telemetry frame",
            ));
        }
        Ok(self.next_frame())
    }

    pub fn next_frame(&mut self) -> Option<(u8, &[u8])> {
        let remaining = &self.bytes[self.consumed..];
        let header = remaining.get(..HEADER_LEN)?;
        let len = u32::from_le_bytes(header[1..].try_into().ok()?) as usize;
        let end = HEADER_LEN.checked_add(len)?;
        let payload = remaining.get(HEADER_LEN..end)?;
        self.consumed += end;
        Some((header[0], payload))
    }

    /// Validate a drained stream at EOF, after processing all complete frames.
    pub fn finish(self) -> io::Result<()> {
        if self.consumed == self.bytes.len() {
            return Ok(());
        }
        Err(io::Error::new(
            io::ErrorKind::UnexpectedEof,
            "Simulator disconnected during a telemetry frame",
        ))
    }
}

/// Viewport projection of one on-demand sample. It uses the same records as
/// capture, but does not advance the periodic archive's clock or status.
pub struct LiveScene {
    pub truth: TruthSnapshot,
    pub pieces: Vec<WirePiece>,
    pub bodies: BTreeMap<String, BodyPose>,
    records: Box<[u8]>,
}

impl LiveScene {
    /// Original validated sample for telemetry subscribers, independent of rendering.
    pub fn records(&self) -> &[u8] {
        &self.records
    }

    pub fn encode(
        truth: TruthSnapshot,
        pieces: &[WirePiece],
        bodies: &BTreeMap<&str, BodyPose>,
    ) -> io::Result<Vec<u8>> {
        let mut records = Vec::new();
        encode_truth_frame(&mut records, &truth)?;
        let mut chunks = Vec::new();
        for (kind, payload) in [
            (FIELD_OBJECTS, WirePiece::encode_batch(pieces)),
            (BODY_POSES, serde_json::to_vec(bodies)?),
        ] {
            ozton_log::observation::encode_in(
                PHYSICS_STREAM,
                &mut chunks,
                kind,
                truth.time_us,
                &payload,
            )?;
            records.extend_from_slice(&chunks);
        }
        Ok(records)
    }

    pub fn decode(payload: &[u8]) -> Option<Self> {
        let packets = receive::packets(payload)?;
        let (first, rest) = packets.split_first()?;
        let truth = receive::truth(first)?;
        let (objects, bodies) = rest.split_at(rest.iter().position(|p| p.kind() == BODY_POSES)?);
        let pieces = receive::chunks(objects, FIELD_OBJECTS)?;
        let count = u16::from_le_bytes(pieces.get(..2)?.try_into().ok()?);
        if WirePiece::batch_len(count) != pieces.len() {
            return None;
        }
        Some(Self {
            records: payload.into(),
            truth,
            pieces: WirePiece::decode_batch(&pieces),
            bodies: serde_json::from_slice(&receive::chunks(bodies, BODY_POSES)?).ok()?,
        })
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum SimSpeed {
    #[default]
    Realtime,
    Scaled(f64),
    Sprint,
}

impl SimSpeed {
    pub fn encode(&self) -> Vec<u8> {
        match *self {
            Self::Realtime => vec![0],
            Self::Sprint => vec![1],
            Self::Scaled(s) => {
                let mut out = Vec::with_capacity(5);
                out.push(2);
                out.extend_from_slice(&(s as f32).to_le_bytes());
                out
            }
        }
    }

    pub fn decode(body: &[u8]) -> Self {
        match body.first().copied().unwrap_or(0) {
            1 => Self::Sprint,
            2 if body.len() >= 5 => {
                let s = f32::from_le_bytes(body[1..5].try_into().unwrap_or([0; 4])) as f64;
                if s.is_finite() && s > 0.0 {
                    Self::Scaled(s.clamp(0.05, 100.0))
                } else {
                    Self::Realtime
                }
            }
            _ => Self::Realtime,
        }
    }
}

/// Bitmask constants for V5 Controller buttons (matching `V5_ControllerIndex`).
pub mod btn {
    pub const L1: u16 = 1 << 0;
    pub const L2: u16 = 1 << 1;
    pub const R1: u16 = 1 << 2;
    pub const R2: u16 = 1 << 3;
    pub const UP: u16 = 1 << 4;
    pub const DOWN: u16 = 1 << 5;
    pub const LEFT: u16 = 1 << 6;
    pub const RIGHT: u16 = 1 << 7;
    pub const X: u16 = 1 << 8;
    pub const B: u16 = 1 << 9;
    pub const Y: u16 = 1 << 10;
    pub const A: u16 = 1 << 11;
}

/// Virtual V5 Controller state (analog sticks in `[-127, 127]` + 12 digital buttons).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct ControllerInput {
    /// 0 = primary, 1 = partner.
    pub id: u8,
    pub connected: bool,
    pub left_x: i8,
    pub left_y: i8,
    pub right_x: i8,
    pub right_y: i8,
    pub buttons: u16,
}

impl Default for ControllerInput {
    fn default() -> Self {
        Self {
            id: 0,
            connected: true,
            left_x: 0,
            left_y: 0,
            right_x: 0,
            right_y: 0,
            buttons: 0,
        }
    }
}

impl ControllerInput {
    pub fn idle(id: u8) -> Self {
        Self {
            id,
            connected: id == 0,
            ..Self::default()
        }
    }

    pub fn released(self) -> Self {
        Self {
            connected: self.connected,
            ..Self::idle(self.id)
        }
    }

    pub fn encode(&self) -> [u8; 8] {
        let mut buf = [0u8; 8];
        buf[0] = self.id;
        buf[1] = u8::from(self.connected);
        buf[2] = self.left_x as u8;
        buf[3] = self.left_y as u8;
        buf[4] = self.right_x as u8;
        buf[5] = self.right_y as u8;
        buf[6..8].copy_from_slice(&self.buttons.to_le_bytes());
        buf
    }

    pub fn decode(b: &[u8]) -> Option<Self> {
        if b.len() < 8 {
            return None;
        }
        Some(Self {
            id: b[0],
            connected: b[1] != 0,
            left_x: b[2] as i8,
            left_y: b[3] as i8,
            right_x: b[4] as i8,
            right_y: b[5] as i8,
            buttons: u16::from_le_bytes([b[6], b[7]]),
        })
    }
}

#[derive(Clone, Debug)]
pub enum HubCommand {
    PieceDrag(PieceDrag),
    GameAction(String),
    SampleScene,
    SetCompetition(u32),
    RunMatch(crate::competition::MatchTiming),
    UsbWrite(Vec<u8>),
    Touch(i16, i16),
    ResetPose(f64, f64, f64),
    SetSpeed(SimSpeed),
    Controller(ControllerInput),
    LoadBehaviors(crate::behavior::Library),
    SetFidelity(SimFidelity),
    RechargeBattery,
    CoolMotors,
    ResetWorld,
    Quit,
}

/// Simulator model state and host resource usage.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct SimHardwareStats {
    #[serde(default, skip_serializing_if = "std::collections::BTreeMap::is_empty")]
    pub cables:
        std::collections::BTreeMap<String, crate::components::mechanical::cable::CableState>,
    pub time_us: u64,
    pub cpu_usage_pct: f32,
    pub memory_rss_kib: u64,
    pub sim_step_us: f32,
    pub realtime_ratio: f32,
    pub battery_energy_wh: f64,
    pub battery_dead: bool,
    pub brain_powered: bool,
    pub fidelity: SimFidelity,
}

/// Truth chassis and diagnostics snapshot with optional CAD screen plane.
#[derive(Clone, Copy, Debug, Default)]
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
    pub competition: crate::competition::Snapshot,
    pub z_m: f64,
    pub pitch_rad: f64,
    pub roll_rad: f64,
    pub screen_plane: Option<ScreenPlane>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct WireJoint {
    pub id: String,
    pub position: f64,
    pub velocity: f64,
    pub is_prismatic: bool,
}

pub fn decode_command(kind: u8, body: &[u8]) -> Option<HubCommand> {
    match kind {
        CMD_USB_WRITE if (1..=4097).contains(&body.len()) => {
            Some(HubCommand::UsbWrite(body.to_vec()))
        }
        CMD_SET_COMP if !body.is_empty() => Some(HubCommand::SetCompetition(u32::from(body[0]))),
        CMD_RUN_MATCH => serde_json::from_slice(body).ok().map(HubCommand::RunMatch),
        CMD_TOUCH if body.len() >= 4 => Some(HubCommand::Touch(
            i16::from_le_bytes([body[0], body[1]]),
            i16::from_le_bytes([body[2], body[3]]),
        )),
        CMD_RESET_POSE if body.len() >= 24 => Some(HubCommand::ResetPose(
            f64::from_le_bytes(body[0..8].try_into().ok()?),
            f64::from_le_bytes(body[8..16].try_into().ok()?),
            f64::from_le_bytes(body[16..24].try_into().ok()?),
        )),
        CMD_SET_SPEED if !body.is_empty() => Some(HubCommand::SetSpeed(SimSpeed::decode(body))),
        CMD_GAME_ACTION if (1..=1024).contains(&body.len()) => Some(HubCommand::GameAction(
            std::str::from_utf8(body).ok()?.to_owned(),
        )),
        CMD_CONTROLLER => ControllerInput::decode(body).map(HubCommand::Controller),
        CMD_SET_FIDELITY => serde_json::from_slice::<SimFidelity>(body)
            .ok()
            .map(HubCommand::SetFidelity),
        CMD_RECHARGE_BATTERY => Some(HubCommand::RechargeBattery),
        CMD_COOL_MOTORS => Some(HubCommand::CoolMotors),
        CMD_RESET_WORLD => Some(HubCommand::ResetWorld),
        CMD_SAMPLE_SCENE if body.is_empty() => Some(HubCommand::SampleScene),
        CMD_LOAD_BEHAVIORS => serde_json::from_slice(body)
            .ok()
            .map(HubCommand::LoadBehaviors),
        CMD_PIECE_DRAG => serde_json::from_slice(body).ok().map(HubCommand::PieceDrag),
        CMD_QUIT => Some(HubCommand::Quit),
        _ => None,
    }
}

/// Rays are finite segments in the simulator's Z-up field coordinates.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub enum PieceDrag {
    Begin { origin: [f64; 3], step: [f64; 3] },
    Move { origin: [f64; 3], step: [f64; 3] },
    End,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn oversized_telemetry_fails_before_reassembly() {
        let mut frames = FrameDecoder::with_capacity(5);
        frames.push(&[MSG_OBSERVATIONS, 255, 255, 255]);
        assert!(frames.next_telemetry().unwrap().is_none());
        frames.push(&[255]);
        assert!(frames.next_telemetry().is_err());
    }

    #[test]
    fn viewport_is_a_complete_native_group() {
        let truth = TruthSnapshot {
            time_us: 42,
            competition: crate::competition::MatchTiming {
                ready_s: 1,
                autonomous_s: 1,
                intermission_s: 0,
                driver_s: 0,
            }
            .snapshot(1234),
            colliding: true,
            pitch_rad: 0.123456789,
            ..Default::default()
        };
        let mut bytes =
            LiveScene::encode(truth, &[WirePiece::default(); 200], &BTreeMap::new()).unwrap();
        let mut decoder = ozton_log::Decoder::default();
        decoder.push(&bytes);
        assert_eq!(
            decoder
                .by_ref()
                .map(|p| p.kind().to_owned())
                .collect::<Vec<_>>(),
            ["ROBOT_POSE", FIELD_OBJECTS, FIELD_OBJECTS, BODY_POSES]
        );
        assert_eq!(decoder.discarded_bytes(), 0);
        let scene = LiveScene::decode(&bytes).unwrap();
        assert_eq!(scene.records(), bytes);
        assert_eq!(scene.truth.pitch_rad, truth.pitch_rad);
        assert_eq!(scene.truth.competition, truth.competition);
        assert!(scene.truth.colliding);
        assert_eq!(scene.pieces.len(), 200);
        bytes.pop();
        assert!(LiveScene::decode(&bytes).is_none());
    }
}
