//! Shared binary IPC protocol between `ozton-sim` and `ozton-hub` / `ozton-cli` / `ozton-sim-opt`.

mod display;
mod frame;
mod live_scene;

pub use display::{decode_display_rgba, encode_display_rgb565, rgb565_to_rgba8, rgb888_to_rgb565};
pub use frame::{FrameDecoder, encode_frame, encode_frame_in};
pub use live_scene::LiveScene;
use serde::{Deserialize, Serialize};

use crate::{
    field::ScoreRecord,
    spec::{PhysicsParams, SimFidelity},
};

pub const MSG_SERIAL: u8 = 0x01;
pub const MSG_TRUTH: u8 = 0x02;
pub const MSG_PIECES: u8 = 0x03;
pub const MSG_JOINTS: u8 = 0x04;
pub const MSG_SCORE: u8 = 0x05;
pub const MSG_DISPLAY: u8 = 0x06;
pub const MSG_BODIES: u8 = 0x07;
pub const MSG_STATS: u8 = 0x08;
pub const MSG_OZLOG: u8 = 0x09;
pub const MSG_STDOUT: u8 = 0x0a;
pub const MSG_LIVE_SCENE: u8 = 0x0b;

/// Rigid body pose in the simulator's Z-up field frame.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct BodyPose {
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub tread_patches: Vec<TreadPatch>,
    /// Simulated centerlines in world coordinates, carried by the chassis entry.
    #[serde(default, skip_serializing_if = "std::collections::BTreeMap::is_empty")]
    pub rubber_band_loops: std::collections::BTreeMap<String, Vec<[f32; 3]>>,
    pub position_m: [f32; 3],
    pub rotation_xyzw: [f32; 4],
}

/// Plane of a flattened tread, expressed in the owning rigid body's frame.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct TreadPatch {
    pub occurrence: Vec<String>,
    pub outward: [f32; 3],
    pub plane_m: f32,
    pub compression_m: f32,
}

pub const DISPLAY_WIDTH: u16 = 480;
/// Height of the firmware drawing area and legacy display frames.
pub const DISPLAY_HEIGHT: u16 = 240;
pub const DISPLAY_HEADER_HEIGHT: u16 = 32;
pub const DISPLAY_LCD_HEIGHT: u16 = DISPLAY_HEIGHT + DISPLAY_HEADER_HEIGHT;

pub const CMD_SET_COMP: u8 = 0x10;
pub const CMD_TOUCH: u8 = 0x11;
pub const CMD_RESET_POSE: u8 = 0x12;
pub const CMD_QUIT: u8 = 0x13;
pub const CMD_SET_SPEED: u8 = 0x14;
pub const CMD_CONTROLLER: u8 = 0x15;
pub const CMD_LOAD_PARAMS: u8 = 0x16;
pub const CMD_RESET_WORLD: u8 = 0x17;
pub const CMD_RECHARGE_BATTERY: u8 = 0x18;
pub const CMD_COOL_MOTORS: u8 = 0x19;
pub const CMD_SET_FIDELITY: u8 = 0x1A;
pub const CMD_GAME_ACTION: u8 = 0x1B;
pub const CMD_SAMPLE_SCENE: u8 = 0x1C;

// V5 competition-control flags carried by SET_COMP and TruthSnapshot.
pub const COMP_DISABLED: u32 = 1 << 0;
pub const COMP_AUTONOMOUS: u32 = 1 << 1;
pub const COMP_CONNECTED: u32 = 1 << 2;
pub const COMP_SYSTEM_FIELD: u32 = 1 << 3;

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
    GameAction(String),
    SampleScene,
    SetCompetition(u32),
    Touch(i16, i16),
    ResetPose(f64, f64, f64),
    SetSpeed(SimSpeed),
    Controller(ControllerInput),
    LoadParams(Box<PhysicsParams>),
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

/// World-space LCD plane in simulator right, forward, up coordinates.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct ScreenPlane {
    pub center: [f32; 3],
    pub right: [f32; 3],
    pub down: [f32; 3],
}

impl ScreenPlane {
    pub fn is_valid(self) -> bool {
        [self.center, self.right, self.down]
            .into_iter()
            .flatten()
            .all(f32::is_finite)
            && self.right.iter().any(|&x| x != 0.0)
            && self.down.iter().any(|&x| x != 0.0)
    }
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
    pub comp_status: u32,
    pub z_m: f64,
    pub pitch_rad: f64,
    pub roll_rad: f64,
    pub screen_plane: Option<ScreenPlane>,
}

impl TruthSnapshot {
    pub const WIRE_LEN: usize = 98;

    pub fn encode(&self) -> Vec<u8> {
        let mut p = vec![0u8; Self::WIRE_LEN];
        p[0..8].copy_from_slice(&self.time_us.to_le_bytes());
        p[8..16].copy_from_slice(&self.x_m.to_le_bytes());
        p[16..24].copy_from_slice(&self.y_m.to_le_bytes());
        p[24..32].copy_from_slice(&self.heading_rad.to_le_bytes());
        p[32..40].copy_from_slice(&self.vx_mps.to_le_bytes());
        p[40..48].copy_from_slice(&self.vy_mps.to_le_bytes());
        p[48..56].copy_from_slice(&self.omega_radps.to_le_bytes());
        p[56..64].copy_from_slice(&self.slip_left_mps.to_le_bytes());
        p[64..72].copy_from_slice(&self.slip_right_mps.to_le_bytes());
        p[72] = u8::from(self.colliding);
        p[73] = (self.comp_status & 0xFF) as u8;
        p[74..82].copy_from_slice(&self.z_m.to_le_bytes());
        p[82..90].copy_from_slice(&self.pitch_rad.to_le_bytes());
        p[90..98].copy_from_slice(&self.roll_rad.to_le_bytes());
        if let Some(screen) = self.screen_plane {
            for v in [screen.center, screen.right, screen.down]
                .into_iter()
                .flatten()
            {
                p.extend_from_slice(&v.to_le_bytes());
            }
        }
        p
    }

    pub fn decode(b: &[u8]) -> Option<Self> {
        if b.len() != Self::WIRE_LEN && b.len() != Self::WIRE_LEN + 36 {
            return None;
        }
        let f64_at = |i: usize| f64::from_le_bytes(b[i..i + 8].try_into().unwrap_or([0; 8]));
        let mut s = Self {
            time_us: u64::from_le_bytes(b[0..8].try_into().unwrap_or([0; 8])),
            x_m: f64_at(8),
            y_m: f64_at(16),
            heading_rad: f64_at(24),
            vx_mps: f64_at(32),
            vy_mps: f64_at(40),
            omega_radps: f64_at(48),
            slip_left_mps: f64_at(56),
            slip_right_mps: f64_at(64),
            colliding: b[72] != 0,
            comp_status: u32::from(b[73]),
            z_m: f64_at(74),
            pitch_rad: f64_at(82),
            roll_rad: f64_at(90),
            ..Self::default()
        };
        if let Some(bytes) = b.get(Self::WIRE_LEN..Self::WIRE_LEN + 36) {
            let axis = |i: usize| {
                std::array::from_fn(|j| {
                    let offset = i + 4 * j;
                    f32::from_le_bytes(bytes[offset..offset + 4].try_into().unwrap())
                })
            };
            let plane = ScreenPlane {
                center: axis(0),
                right: axis(12),
                down: axis(24),
            };
            s.screen_plane = plane.is_valid().then_some(plane);
        }
        Some(s)
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct WirePiece {
    pub kind_code: u8,
    pub variant: u8,
    pub active: bool,
    pub moved: bool,
    pub x_m: f32,
    pub y_m: f32,
    pub z_m: f32,
    pub quat_mq: [f32; 4],
}

impl WirePiece {
    const WIRE_LEN: usize = 32;

    fn batch_len(count: u16) -> usize {
        2 + usize::from(count) * Self::WIRE_LEN
    }

    pub fn encode_batch(pieces: &[Self]) -> Vec<u8> {
        let count = u16::try_from(pieces.len()).unwrap_or(u16::MAX);
        let mut payload = Vec::with_capacity(Self::batch_len(count));
        payload.extend_from_slice(&count.to_le_bytes());
        for p in pieces.iter().take(usize::from(count)) {
            let kind_flags = (p.kind_code & 0x7F) | if p.active { 0x80 } else { 0x00 };
            let moved_flag = u16::from(p.moved);
            payload.push(kind_flags);
            payload.push(p.variant);
            payload.extend_from_slice(&moved_flag.to_le_bytes());
            payload.extend_from_slice(&p.x_m.to_le_bytes());
            payload.extend_from_slice(&p.y_m.to_le_bytes());
            payload.extend_from_slice(&p.z_m.to_le_bytes());
            for comp in p.quat_mq {
                payload.extend_from_slice(&comp.to_le_bytes());
            }
        }
        payload
    }

    pub fn decode_batch(b: &[u8]) -> Vec<Self> {
        if b.len() < 2 {
            return Vec::new();
        }
        let count = u16::from_le_bytes([b[0], b[1]]) as usize;
        let avail = (b.len() - 2) / Self::WIRE_LEN;
        let n = count.min(avail);
        let mut out = Vec::with_capacity(n);
        let f32_at =
            |s: &[u8], i: usize| f32::from_le_bytes(s[i..i + 4].try_into().unwrap_or([0; 4]));
        for idx in 0..n {
            let rec = &b[2 + idx * Self::WIRE_LEN..2 + (idx + 1) * Self::WIRE_LEN];
            let kind_flags = rec[0];
            out.push(Self {
                kind_code: kind_flags & 0x7F,
                variant: rec[1],
                active: (kind_flags & 0x80) != 0,
                moved: u16::from_le_bytes([rec[2], rec[3]]) != 0,
                x_m: f32_at(rec, 4),
                y_m: f32_at(rec, 8),
                z_m: f32_at(rec, 12),
                quat_mq: [
                    f32_at(rec, 16),
                    f32_at(rec, 20),
                    f32_at(rec, 24),
                    f32_at(rec, 28),
                ],
            });
        }
        out
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct WireJoint {
    pub id: String,
    pub position: f64,
    pub velocity: f64,
    pub is_prismatic: bool,
}

pub fn encode_joints(joints: &[WireJoint]) -> Vec<u8> {
    serde_json::to_vec(joints).unwrap_or_default()
}

pub fn decode_joints(b: &[u8]) -> Vec<WireJoint> {
    serde_json::from_slice(b).unwrap_or_default()
}

pub fn encode_score(score: &ScoreRecord) -> Vec<u8> {
    serde_json::to_vec(score).unwrap_or_default()
}

pub fn decode_score(b: &[u8]) -> Option<ScoreRecord> {
    ScoreRecord::decode(b)
}

pub fn encode_stats(stats: &SimHardwareStats) -> Vec<u8> {
    serde_json::to_vec(stats).unwrap_or_default()
}

pub fn decode_stats(b: &[u8]) -> Option<SimHardwareStats> {
    serde_json::from_slice(b).ok()
}

pub fn decode_command(kind: u8, body: &[u8]) -> Option<HubCommand> {
    match kind {
        CMD_SET_COMP if !body.is_empty() => Some(HubCommand::SetCompetition(u32::from(body[0]))),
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
        CMD_LOAD_PARAMS => serde_json::from_slice::<PhysicsParams>(body)
            .ok()
            .map(|p| HubCommand::LoadParams(Box::new(p))),
        CMD_SET_FIDELITY => serde_json::from_slice::<SimFidelity>(body)
            .ok()
            .map(HubCommand::SetFidelity),
        CMD_RECHARGE_BATTERY => Some(HubCommand::RechargeBattery),
        CMD_COOL_MOTORS => Some(HubCommand::CoolMotors),
        CMD_RESET_WORLD => Some(HubCommand::ResetWorld),
        CMD_SAMPLE_SCENE if body.is_empty() => Some(HubCommand::SampleScene),
        CMD_QUIT => Some(HubCommand::Quit),
        _ => None,
    }
}
