//! Ordered batches of small, timestamped camera and robot poses.
use std::{sync::Arc, time::Instant};

use axum::{
    extract::{Path as Route, Request, State},
    http::StatusCode,
};

use super::{
    cameras::store,
    http::{body, upload_revocation, validate_id, Connection},
    AlignedFrame, Camera, Pose, RobotReference, Sample,
};
use crate::field_map::Identity;

pub(super) const MAX_POSES: usize = 16;
const MAX_BODY: usize = 32 * 1024;

pub(super) async fn ingest(
    State(state): State<Connection>,
    Route(id): Route<String>,
    request: Request,
) -> Result<StatusCode, StatusCode> {
    validate_id(&id)?;
    let permit = Arc::clone(&state.uploads)
        .try_acquire_owned()
        .map_err(|_| StatusCode::TOO_MANY_REQUESTS)?;
    let revoked = upload_revocation(&request);
    let bytes = body(request, super::pose_wire::MEDIA_TYPE, MAX_BODY).await?;
    let poses = super::pose_wire::decode(&bytes)?;

    tokio::task::spawn_blocking(move || {
        let _permit = permit;
        store(&state.data, id, revoked.as_deref(), |camera, publisher| {
            store_poses(
                camera,
                publisher,
                poses,
                &bytes[ozton_log::FILE_HEADER.len()..],
            )
        })
    })
    .await
    .map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)?
}

fn store_poses(
    camera: &mut Camera,
    publisher: &str,
    poses: Vec<Pose>,
    frames: &[u8],
) -> Result<StatusCode, StatusCode> {
    // A lost HTTP response can leave the sender unsure whether Hub wrote the batch.
    // Acknowledge an exact resend without extending the live sample's lifetime.
    if camera.last_pose_batch.as_deref() == Some(&poses) {
        return Ok(StatusCode::NO_CONTENT);
    }
    let map = &crate::field_map::field_map().identity;
    validate(camera, &poses, camera.last_reference.as_ref(), map)?;

    {
        let mut history = camera
            .history
            .lock()
            .map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)?;
        let history = &mut history.rows;
        if history.is_empty() {
            let mut metadata = Vec::new();
            ozton_log::encode(
                &mut metadata,
                "STREAM_CONTEXT",
                None,
                [
                    ("publisher", ozton_log::Value::Text(publisher)),
                    ("clock", ozton_log::Value::Text("unix_microseconds")),
                ],
            )
            .map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)?;
            camera.feed.set_metadata(metadata);
        }
        if !camera.feed.publish(frames) {
            return Err(StatusCode::SERVICE_UNAVAILABLE);
        }
        let mut decoder = ozton_log::Decoder::default();
        decoder.push(frames);
        for packet in decoder {
            let ordinal = history.back().map_or(1, |row| row.line + 1);
            if history.len() >= 2048 {
                history.pop_front();
            }
            history.push_back(crate::log::Row::from_packet(&packet, ordinal));
        }
    }
    let received = Instant::now();
    if let Some(frame) = &camera.frame {
        if let Some((pose, projection)) = poses.iter().rev().find_map(|pose| {
            let projection = pose.projection.as_ref()?;
            (projection.field_map.is_some()
                && projection.frame_sequence == Some(frame.value.sequence))
            .then_some((pose, projection))
        }) {
            camera.alignment = Some(Arc::new(Sample {
                received,
                value: AlignedFrame {
                    frame: frame.clone(),
                    pose: pose.clone(),
                    projection: projection.clone(),
                },
            }));
        }
    }
    if let Some(reference) = poses
        .iter()
        .rev()
        .find_map(|pose| pose.robot_reference.as_ref())
    {
        camera.last_reference = Some(reference.clone());
    }
    camera.pose = poses
        .last()
        .cloned()
        .map(|value| Sample { received, value });
    camera.last_pose_batch = Some(Arc::new(poses));
    Ok(StatusCode::NO_CONTENT)
}

fn validate<'a>(
    camera: &Camera,
    poses: &'a [Pose],
    mut previous_reference: Option<&'a RobotReference>,
    map: &Identity,
) -> Result<(), StatusCode> {
    let last = camera.pose.as_ref().map(|pose| &pose.value);
    let mut sequence = last.map_or(0, |pose| pose.sequence);
    let mut exposure = last.and_then(|pose| pose.capture_time_unix_us);
    for pose in poses {
        let capture = pose.capture_time_unix_us.ok_or(StatusCode::BAD_REQUEST)?;
        if pose.sequence == 0
            || !(1..=(1 << 53)).contains(&capture)
            || pose.field_map.as_ref() != Some(map)
            || ![pose.x_m, pose.y_m, pose.heading_rad]
                .iter()
                .all(|value| value.is_finite())
            || pose.projection.as_ref().is_some_and(|projection| {
                !projection.valid()
                    || projection
                        .frame_sequence
                        .is_none_or(|sequence| sequence == 0)
                    || projection
                        .field_map
                        .as_ref()
                        .is_some_and(|identity| identity != map)
            })
            || pose.viewpoint.as_ref().is_some_and(|viewpoint| {
                !viewpoint.valid()
                    || viewpoint.frame_sequence.is_some()
                    || viewpoint.field_map.as_ref() != Some(map)
                    || viewpoint
                        .image_aspect_ratio
                        .is_none_or(|aspect| !aspect.is_finite() || aspect <= 0.0)
            })
        {
            return Err(StatusCode::BAD_REQUEST);
        }
        if pose.sequence <= sequence || exposure.is_some_and(|previous| previous >= capture) {
            return Err(StatusCode::CONFLICT);
        }
        if let Some(reference) = &pose.robot_reference {
            if capture != reference.capture_unix_us || !reference.valid() {
                return Err(StatusCode::BAD_REQUEST);
            }
            if previous_reference.is_some_and(|last| {
                last.lock_id == reference.lock_id
                    && (last.tag_id != reference.tag_id
                        || last.capture_unix_us >= reference.capture_unix_us)
            }) {
                return Err(StatusCode::CONFLICT);
            }
            previous_reference = Some(reference);
        }
        sequence = pose.sequence;
        exposure = Some(capture);
    }
    Ok(())
}
