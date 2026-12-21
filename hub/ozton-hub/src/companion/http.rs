//! HTTP adapter for companion/v1.
use std::{
    io::Cursor,
    path::Path as FsPath,
    sync::{Arc, Mutex},
    time::{Duration, Instant},
};

use axum::{
    Json, Router,
    body::to_bytes,
    extract::{Path, Request, State},
    http::{StatusCode, header},
    middleware::{self, Next},
    response::Response,
    routing::{get, post},
};
use image::{ImageFormat, ImageReader, Limits};
use subtle::ConstantTimeEq;
use tokio::sync::Semaphore;

use super::{Camera, Data, Frame, MAX_CAMERAS, Pose, Sample};

pub(super) const MAX_JPEG: usize = 1024 * 1024;
const MAX_EDGE: u32 = 1280;
const BODY_TIMEOUT: Duration = Duration::from_secs(3);

#[derive(Clone)]
pub(super) struct Connection {
    authorization: Arc<str>,
    pub(super) data: Arc<Mutex<Data>>,
    uploads: Arc<Semaphore>,
}

pub(super) fn router(token: String, data: Arc<Mutex<Data>>) -> Router {
    let state = Connection {
        authorization: format!("Bearer {token}").into(),
        data,
        uploads: Arc::new(Semaphore::new(4)),
    };
    Router::new()
        .route("/v1/status", get(status))
        .route("/v1/cameras/{id}/frame", post(frame))
        .route("/v1/cameras/{id}/pose", post(pose))
        .route("/v1/cameras/{id}/diagnostics", post(super::journal::ingest))
        .route_layer(middleware::from_fn_with_state(state.clone(), authenticate))
        .with_state(state)
}

async fn authenticate(
    State(state): State<Connection>,
    request: Request,
    next: Next,
) -> Result<Response, StatusCode> {
    let valid = request
        .headers()
        .get(header::AUTHORIZATION)
        .is_some_and(|h| h.as_bytes().ct_eq(state.authorization.as_bytes()).into());
    if !valid {
        return Err(StatusCode::UNAUTHORIZED);
    }
    Ok(next.run(request).await)
}

async fn status(State(state): State<Connection>) -> Json<serde_json::Value> {
    let data = state.data.lock().expect("companion data lock poisoned");
    Json(serde_json::json!({
        "schema_version": 1,
        "field_map": crate::field_map::field_map().identity,
        "sessions": data.sessions,
        "robot_tag": data.robot_tag
    }))
}

async fn frame(
    State(state): State<Connection>,
    Path(id): Path<String>,
    request: Request,
) -> Result<StatusCode, StatusCode> {
    validate_id(&id)?;
    let sequence = request
        .headers()
        .get("x-ozton-sequence")
        .and_then(|header| header.to_str().ok())
        .and_then(|value| value.parse::<u64>().ok())
        .filter(|sequence| *sequence > 0)
        .ok_or(StatusCode::BAD_REQUEST)?;
    let permit = Arc::clone(&state.uploads)
        .try_acquire_owned()
        .map_err(|_| StatusCode::TOO_MANY_REQUESTS)?;
    let bytes = body(request, "image/jpeg", MAX_JPEG).await?;
    let image = tokio::task::spawn_blocking(move || {
        let _permit = permit;
        let mut reader = ImageReader::with_format(Cursor::new(bytes), ImageFormat::Jpeg);
        let mut limits = Limits::default();
        limits.max_image_width = Some(MAX_EDGE);
        limits.max_image_height = Some(MAX_EDGE);
        limits.max_alloc = Some(u64::from(MAX_EDGE).pow(2) * 8);
        reader.limits(limits);
        reader.decode().map(image::DynamicImage::into_rgba8)
    })
    .await
    .map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)?
    .map_err(|_| StatusCode::UNPROCESSABLE_ENTITY)?;
    let frame = Arc::new(Frame {
        sequence,
        width: image.width() as usize,
        height: image.height() as usize,
        rgba: image.into_raw(),
    });
    store(&state, id, |camera, _, _| {
        replace(&mut camera.frame, frame, sequence, |frame| frame.sequence)
    })
}

async fn pose(
    State(state): State<Connection>,
    Path(id): Path<String>,
    request: Request,
) -> Result<StatusCode, StatusCode> {
    validate_id(&id)?;
    let permit = Arc::clone(&state.uploads)
        .try_acquire_owned()
        .map_err(|_| StatusCode::TOO_MANY_REQUESTS)?;
    let bytes = body(request, "application/json", 2048).await?;
    let pose: Pose = serde_json::from_slice(&bytes).map_err(|_| StatusCode::BAD_REQUEST)?;
    let map = &crate::field_map::field_map().identity;
    if pose.sequence == 0
        || pose
            .capture_time_unix_us
            .is_some_and(|time| !(1..=(1 << 53)).contains(&time))
        || pose
            .field_map
            .as_ref()
            .is_some_and(|identity| identity != map)
        || ![pose.x_m, pose.y_m, pose.heading_rad]
            .iter()
            .all(|v| v.is_finite())
        || pose.projection.as_ref().is_some_and(|projection| {
            !projection.valid()
                || projection
                    .field_map
                    .as_ref()
                    .is_some_and(|identity| identity != map)
        })
    {
        return Err(StatusCode::BAD_REQUEST);
    }
    tokio::task::spawn_blocking(move || {
        let _permit = permit;
        store(&state, id, |camera, runs, publisher| {
            store_pose(camera, runs, publisher, pose)
        })
    })
    .await
    .map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)?
}

fn store_pose(
    camera: &mut Camera,
    runs: Option<&FsPath>,
    publisher: &str,
    pose: Pose,
) -> Result<StatusCode, StatusCode> {
    if runs.is_some() && (pose.capture_time_unix_us.is_none() || pose.field_map.is_none()) {
        return Err(StatusCode::BAD_REQUEST);
    }
    if camera.pose.as_ref().is_some_and(|previous| {
        previous.value.sequence >= pose.sequence
            || previous
                .value
                .capture_time_unix_us
                .zip(pose.capture_time_unix_us)
                .is_some_and(|(previous, current)| previous >= current)
    }) {
        return Err(StatusCode::CONFLICT);
    }
    let paired = pose
        .projection
        .as_ref()
        .filter(|projection| projection.field_map.is_some())
        .and_then(|projection| {
            let frame = camera
                .frame
                .as_ref()
                .filter(|frame| frame.value.sequence == projection.frame_sequence)?;
            Some((projection, frame.clone()))
        });
    let map = pose.field_map.as_ref().or_else(|| {
        paired
            .as_ref()
            .filter(|(_, frame)| frame.received.elapsed() < super::STALE_AFTER)
            .and_then(|(projection, _)| projection.field_map.as_ref())
    });
    let references = Arc::clone(&camera.references);
    let mut trace = references.lock().expect("reference trace lock poisoned");
    if let Some(reference) = &pose.robot_reference {
        if map.is_none()
            || !reference.valid()
            || pose
                .capture_time_unix_us
                .is_some_and(|time| time != reference.capture_unix_us)
        {
            return Err(StatusCode::BAD_REQUEST);
        }
        if !trace.accepts(reference, pose.sequence) {
            return Err(StatusCode::CONFLICT);
        }
    }
    if let (Some(runs), Some(map)) = (runs, map) {
        if pose.capture_time_unix_us.is_some() || pose.robot_reference.is_some() {
            record(camera, runs, publisher, &pose, map)?;
        }
    }
    if let Some(reference) = &pose.robot_reference {
        trace.append(reference.clone(), pose.sequence);
    }
    let status = replace(&mut camera.pose, pose.clone(), pose.sequence, |pose| {
        pose.sequence
    })?;
    if let Some((projection, frame)) = paired {
        camera.alignment = Some(Arc::new(Sample {
            received: Instant::now(),
            value: super::AlignedFrame {
                frame,
                pose: pose.clone(),
                projection: projection.clone(),
            },
        }));
    }
    Ok(status)
}

fn record(
    camera: &mut Camera,
    runs: &FsPath,
    publisher: &str,
    pose: &Pose,
    map: &crate::field_map::Identity,
) -> Result<(), StatusCode> {
    let disk_error = |error: std::io::Error| {
        crate::desktop_journal::event("ERROR", "camera recording", error.to_string());
        StatusCode::INTERNAL_SERVER_ERROR
    };
    if camera.recording.is_none() {
        let recording = super::recording::Recording::create(runs, publisher).map_err(disk_error)?;
        crate::desktop_journal::event(
            "INFO",
            "camera recording",
            recording.path.display().to_string(),
        );
        camera.recording = Some(Arc::new(recording));
    }
    let result = camera
        .recording
        .as_ref()
        .expect("recording opened")
        .append(pose, map);
    if let Err(error) = result {
        camera.recording = None;
        return Err(disk_error(error));
    }
    Ok(())
}

pub(super) fn validate_id(id: &str) -> Result<(), StatusCode> {
    ((1..=64).contains(&id.len())
        && id
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b == b'-' || b == b'_'))
    .then_some(())
    .ok_or(StatusCode::BAD_REQUEST)
}

pub(super) async fn body(
    request: Request,
    mime: &str,
    limit: usize,
) -> Result<axum::body::Bytes, StatusCode> {
    let content_type = request
        .headers()
        .get(header::CONTENT_TYPE)
        .and_then(|h| h.to_str().ok());
    if !content_type.is_some_and(|value| value.split(';').next() == Some(mime)) {
        return Err(StatusCode::UNSUPPORTED_MEDIA_TYPE);
    }
    tokio::time::timeout(BODY_TIMEOUT, to_bytes(request.into_body(), limit))
        .await
        .map_err(|_| StatusCode::REQUEST_TIMEOUT)?
        .map_err(|_| StatusCode::PAYLOAD_TOO_LARGE)
}

fn store(
    state: &Connection,
    id: String,
    update: impl FnOnce(&mut Camera, Option<&FsPath>, &str) -> Result<StatusCode, StatusCode>,
) -> Result<StatusCode, StatusCode> {
    let mut data = state.data.lock().expect("companion data lock poisoned");
    data.cameras.retain(|_, camera| camera.active());
    if data.cameras.len() >= MAX_CAMERAS && !data.cameras.contains_key(&id) {
        return Err(StatusCode::TOO_MANY_REQUESTS);
    }
    let Data {
        cameras, runs_dir, ..
    } = &mut *data;
    update(
        cameras.entry(id.clone()).or_default(),
        runs_dir.as_deref(),
        &id,
    )
}

fn replace<T>(
    slot: &mut Option<Sample<T>>,
    value: T,
    sequence: u64,
    previous: impl FnOnce(&T) -> u64,
) -> Result<StatusCode, StatusCode> {
    if slot
        .as_ref()
        .is_some_and(|sample| previous(&sample.value) >= sequence)
    {
        return Err(StatusCode::CONFLICT);
    }
    *slot = Some(Sample {
        received: Instant::now(),
        value,
    });
    Ok(StatusCode::NO_CONTENT)
}
