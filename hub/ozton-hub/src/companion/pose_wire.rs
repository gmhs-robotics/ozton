//! Decode the native phone upload into the live camera model. Recording retains the raw frames.
use axum::http::StatusCode;
use ozton_log::{self as wire, Packet, PoseMethod, flat};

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
        if packet.stream_id() != 0 {
            return Err(invalid);
        }
        let record = packet.record();
        if let Some(camera) = record.payload_as_camera_pose() {
            if poses.len() >= super::poses::MAX_POSES {
                return Err(invalid);
            }
            poses.push(camera_pose(camera, packet.micros().ok_or(invalid)?).ok_or(invalid)?);
        } else if let Some(observed) = record.payload_as_robot_pose() {
            let camera = poses.last_mut().ok_or(invalid)?;
            let observation = observed.observation().ok_or(invalid)?;
            if camera.robot_reference.is_some()
                || observation.sequence() != camera.sequence
                || packet.micros() != camera.capture_time_unix_us
                || identity(observation.field_map()) != camera.field_map
            {
                return Err(invalid);
            }
            camera.robot_reference = Some(reference(&packet, observation).ok_or(invalid)?);
        } else {
            return Err(invalid);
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

fn identity(map: flat::FieldMap<'_>) -> Option<Identity> {
    Some(Identity {
        id: map.id().to_owned().into(),
        revision: map.revision().try_into().ok()?,
    })
}

fn camera_pose(camera: flat::CameraPose<'_>, micros: u64) -> Option<Pose> {
    let position = camera.position();
    Some(Pose {
        sequence: camera.sequence(),
        capture_time_unix_us: Some(micros),
        field_map: Some(identity(camera.field_map())?),
        x_m: position.x_m() as f32,
        y_m: position.y_m() as f32,
        heading_rad: position.heading_rad() as f32,
        projection: camera.projection().map(projection).transpose().ok()?,
        viewpoint: camera.viewpoint().map(projection).transpose().ok()?,
        robot_reference: None,
    })
}

fn projection(projection: flat::CameraProjection<'_>) -> Result<Projection, ()> {
    let vector = |v: &flat::Vector3| [v.x() as f32, v.y() as f32, v.z() as f32];
    Ok(Projection {
        field_map: projection
            .field_map()
            .map(|map| identity(map).ok_or(()))
            .transpose()?,
        frame_sequence: projection.frame_sequence(),
        image_aspect_ratio: projection.image_aspect_ratio().map(|v| v as f32),
        height_m: projection.height_m() as f32,
        forward: vector(projection.forward()),
        up: vector(projection.up()),
        fx: projection.fx() as f32,
        fy: projection.fy() as f32,
        cx: projection.cx() as f32,
        cy: projection.cy() as f32,
    })
}

fn reference(packet: &Packet, observation: flat::Observation<'_>) -> Option<RobotReference> {
    let pose = packet.robot_pose()?;
    if pose.method != PoseMethod::Observed {
        return None;
    }
    Some(RobotReference {
        lock_id: observation.lock_id().into(),
        tag_id: observation.tag_id().try_into().ok()?,
        capture_unix_us: packet.micros()?,
        x_m: pose.x_m as f32,
        y_m: pose.y_m as f32,
        heading_rad: pose.heading_rad as f32,
        confidence: observation.confidence() as f32,
        reprojection_rmse_px: observation.reprojection_rmse_px() as f32,
        uncertainty: pose.uncertainty,
    })
}
