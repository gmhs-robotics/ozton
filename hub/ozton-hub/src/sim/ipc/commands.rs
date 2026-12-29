//! Outbound simulator commands and resumable frame writes.
use std::io::{ErrorKind, Write};

use ozton_simulator::{
    protocol::{
        encode_frame, ControllerInput, SimSpeed, CMD_CONTROLLER, CMD_LOAD_PARAMS, CMD_QUIT,
        CMD_RESET_POSE, CMD_RESET_WORLD, CMD_SET_COMP, CMD_SET_SPEED, CMD_TOUCH,
    },
    PhysicsParams, SimFidelity,
};

pub enum SimCommand {
    PieceDrag(ozton_simulator::protocol::PieceDrag),
    GameAction(String),
    SetCompetition(u32),
    Touch(i16, i16),
    ResetPose(f64, f64, f64),
    SetSpeed(SimSpeed),
    Controller(ControllerInput),
    LoadParams(Box<PhysicsParams>),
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
            SimCommand::LoadParams(params) => {
                let json = serde_json::to_vec(&params).ok()?;
                encode_frame(CMD_LOAD_PARAMS, &json)
            }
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
pub(super) fn flush_frame(writer: &mut impl Write, pending: &mut Vec<u8>) -> std::io::Result<()> {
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
