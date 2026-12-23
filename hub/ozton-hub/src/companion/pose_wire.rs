//! Decode the native phone upload into the live camera model. Recording retains the raw frames.
use axum::http::StatusCode;
use ozton_log::{self as wire, Packet, PoseMethod, Value};

use super::{Pose, RobotReference};
use crate::field_map::Identity;

pub(super) const MEDIA_TYPE: &str = "application/vnd.ozton.ozlog";

pub(super) fn decode(bytes: &[u8]) -> Result<Vec<Pose>, StatusCode> {
    let invalid = StatusCode::BAD_REQUEST;
    let frames = bytes.strip_prefix(wire::FILE_HEADER).ok_or(invalid)?;
    let mut decoder = wire::Decoder::default();
    decoder.push(frames);
    decoder.end_input();
    let declaration = decoder.next().ok_or(invalid)?;
    if declaration.stream_id() != 0
        || wire::Source::from_packet(&declaration) != Some(wire::Source::ExternalObservation)
    {
        return Err(invalid);
    }
    let mut poses: Vec<Pose> = Vec::new();
    for packet in decoder.by_ref() {
        if packet.stream_id() != 0
            || (packet.kind() == "CAMERA_POSE" && poses.len() >= super::poses::MAX_POSES)
        {
            return Err(invalid);
        }
        match packet.kind() {
            "CAMERA_POSE" => poses.push(camera_pose(&packet).ok_or(invalid)?),
            "ROBOT_POSE" => {
                let pose = poses.last_mut().ok_or(invalid)?;
                if pose.robot_reference.is_some()
                    || unsigned(&packet, "sequence") != Some(pose.sequence)
                    || packet.micros() != pose.capture_time_unix_us
                    || identity(&packet) != pose.field_map
                {
                    return Err(invalid);
                }
                pose.robot_reference = Some(reference(&packet).ok_or(invalid)?);
            }
            _ => return Err(invalid),
        }
    }
    if poses.is_empty()
        || decoder.corrupt() != 0
        || decoder.discarded_bytes() != 0
        || decoder.trailing_bytes() != 0
    {
        return Err(invalid);
    }
    Ok(poses)
}

fn value<'a>(packet: &'a Packet, key: &str) -> Option<Value<'a>> {
    packet
        .fields()
        .filter(|(name, _)| *name == key)
        .map(|(_, value)| value)
        .last()
}

fn unsigned(packet: &Packet, key: &str) -> Option<u64> {
    match value(packet, key)? {
        Value::Unsigned(value) => Some(value),
        _ => None,
    }
}

fn text<'a>(packet: &'a Packet, key: &str) -> Option<&'a str> {
    match value(packet, key)? {
        Value::Text(value) => Some(value),
        _ => None,
    }
}

fn number(packet: &Packet, key: &str) -> Option<f32> {
    let value = value(packet, key)?.as_number()? as f32;
    value.is_finite().then_some(value)
}

fn identity(packet: &Packet) -> Option<Identity> {
    Some(Identity {
        id: text(packet, "field_map_id")?.into(),
        revision: unsigned(packet, "field_map_revision")?.try_into().ok()?,
    })
}

fn camera_pose(packet: &Packet) -> Option<Pose> {
    let optics = |key| match value(packet, key) {
        Some(Value::Text(json)) => serde_json::from_str(json).ok().map(Some),
        None => Some(None),
        _ => None,
    };
    Some(Pose {
        sequence: unsigned(packet, "sequence")?,
        capture_time_unix_us: Some(packet.micros()?),
        field_map: Some(identity(packet)?),
        x_m: number(packet, "x_m")?,
        y_m: number(packet, "y_m")?,
        heading_rad: number(packet, "heading_rad")?,
        projection: optics("projection")?,
        viewpoint: optics("viewpoint")?,
        robot_reference: None,
    })
}

fn reference(packet: &Packet) -> Option<RobotReference> {
    let pose = packet.robot_pose()?;
    if pose.method != PoseMethod::Observed {
        return None;
    }
    Some(RobotReference {
        lock_id: text(packet, "lock_id")?.into(),
        tag_id: unsigned(packet, "tag_id")?.try_into().ok()?,
        capture_unix_us: packet.micros()?,
        x_m: pose.x_m as f32,
        y_m: pose.y_m as f32,
        heading_rad: pose.heading_rad as f32,
        confidence: number(packet, "confidence")?,
        reprojection_rmse_px: number(packet, "reprojection_rmse_px")?,
        uncertainty: pose.uncertainty,
    })
}
