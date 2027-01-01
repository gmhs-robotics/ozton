//! Decode native phone uploads into the live camera model.
use std::collections::BTreeMap;

use axum::http::StatusCode;
use ozton_log::{self as wire, PoseMethod, RobotPose, Value};

use super::{Pose, Projection, RobotReference};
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
        let micros = packet.micros().ok_or(invalid)?;
        if packet.stream_id() != 0 {
            return Err(invalid);
        }
        let mut fields = BTreeMap::new();
        for (name, value) in packet.fields() {
            if fields.insert(name, value).is_some() {
                return Err(invalid);
            }
        }
        let field = |key: &str| fields.get(key).copied();
        match packet.kind() {
            "CAMERA_POSE" if poses.len() < super::poses::MAX_POSES => {
                poses.push(camera_pose(&fields, micros).ok_or(invalid)?);
            }
            "ROBOT_POSE" => {
                let camera = poses.last_mut().ok_or(invalid)?;
                if camera.robot_reference.is_some()
                    || unsigned(field("sequence")) != Some(camera.sequence)
                    || camera.capture_time_unix_us != Some(micros)
                    || identity(field) != camera.field_map
                {
                    return Err(invalid);
                }
                camera.robot_reference = Some(reference(field, micros).ok_or(invalid)?);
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

fn text(value: Option<Value<'_>>) -> Option<&str> {
    match value? {
        Value::Text(text) => Some(text),
        _ => None,
    }
}

fn unsigned(value: Option<Value<'_>>) -> Option<u64> {
    match value? {
        Value::Unsigned(number) => Some(number),
        _ => None,
    }
}

fn number(value: Option<Value<'_>>) -> Option<f64> {
    match value? {
        Value::Number(number) if number.is_finite() => Some(number),
        _ => None,
    }
}

fn optional<T>(
    value: Option<Value<'_>>,
    parse: impl FnOnce(Option<Value<'_>>) -> Option<T>,
) -> Option<Option<T>> {
    match value {
        None => Some(None),
        Some(_) => parse(value).map(Some),
    }
}

fn identity<'a>(field: impl Fn(&str) -> Option<Value<'a>>) -> Option<Identity> {
    Some(Identity {
        id: text(field("field_map_id"))?.to_owned().into(),
        revision: unsigned(field("field_map_revision"))?.try_into().ok()?,
    })
}

fn camera_pose(fields: &BTreeMap<&str, Value<'_>>, micros: u64) -> Option<Pose> {
    let field = |key: &str| fields.get(key).copied();
    Some(Pose {
        sequence: unsigned(field("sequence"))?,
        capture_time_unix_us: Some(micros),
        field_map: Some(identity(field)?),
        x_m: number(field("x_m"))? as f32,
        y_m: number(field("y_m"))? as f32,
        heading_rad: number(field("heading_rad"))? as f32,
        projection: projection(fields, "projection.")?,
        viewpoint: projection(fields, "viewpoint.")?,
        robot_reference: None,
    })
}

fn projection(fields: &BTreeMap<&str, Value<'_>>, prefix: &str) -> Option<Option<Projection>> {
    if !fields.keys().any(|key| key.starts_with(prefix)) {
        return Some(None);
    }
    let field = |name: &str| fields.get(format!("{prefix}{name}").as_str()).copied();
    let coordinate = |name: &str| number(field(name)).map(|value| value as f32);
    let field_map = match (field("field_map_id"), field("field_map_revision")) {
        (None, None) => None,
        _ => Some(identity(field)?),
    };
    Some(Some(Projection {
        field_map,
        frame_sequence: optional(field("sequence"), unsigned)?,
        image_aspect_ratio: optional(field("aspect"), number)?.map(|value| value as f32),
        height_m: coordinate("height_m")?,
        forward: [
            coordinate("forward_x")?,
            coordinate("forward_y")?,
            coordinate("forward_z")?,
        ],
        up: [
            coordinate("up_x")?,
            coordinate("up_y")?,
            coordinate("up_z")?,
        ],
        fx: coordinate("fx")?,
        fy: coordinate("fy")?,
        cx: coordinate("cx")?,
        cy: coordinate("cy")?,
    }))
}

fn reference<'a>(field: impl Fn(&str) -> Option<Value<'a>>, micros: u64) -> Option<RobotReference> {
    let pose = RobotPose::from_fields(&field)?;
    if pose.method != PoseMethod::Observed {
        return None;
    }
    Some(RobotReference {
        lock_id: text(field("lock_id"))?.into(),
        tag_id: unsigned(field("tag_id"))?.try_into().ok()?,
        capture_unix_us: micros,
        x_m: pose.x_m as f32,
        y_m: pose.y_m as f32,
        heading_rad: pose.heading_rad as f32,
        confidence: number(field("confidence"))? as f32,
        reprojection_rmse_px: number(field("reprojection_rmse_px"))? as f32,
        uncertainty: pose.uncertainty,
    })
}
