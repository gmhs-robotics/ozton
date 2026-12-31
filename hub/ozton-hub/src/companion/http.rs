//! HTTP adapter for companion/v1.
use std::{
    io::Cursor,
    sync::{atomic::AtomicBool, Arc, Mutex},
    time::{Duration, Instant},
};

use axum::{
    body::{to_bytes, Body},
    extract::{Path, Request, State},
    http::{header, HeaderMap, StatusCode},
    middleware::{self, Next},
    response::Response,
    routing::{get, post},
    Json, Router,
};
use futures_util::StreamExt;
use image::{ImageFormat, ImageReader, Limits};
use ozton_simulation_runner::batch::{jobs, progress};
use subtle::ConstantTimeEq;
use tokio::sync::Semaphore;

use super::{cameras::store, pairing::Phones, Data, Frame, Sample};

pub(super) const MAX_JPEG: usize = 1024 * 1024;
const MAX_EDGE: u32 = 1280;
const BODY_TIMEOUT: Duration = Duration::from_secs(3);

#[derive(Clone)]
pub(super) struct Connection {
    authorization: Arc<str>,
    phones: Arc<Mutex<Phones>>,
    pub(super) data: Arc<Mutex<Data>>,
    pub(super) viewers: super::stream::Viewers,
    pub(super) renders: Arc<Semaphore>,
    pub(super) motion: Arc<Semaphore>,
    pub(super) uploads: Arc<Semaphore>,
}

pub(super) fn router(token: String, data: Arc<Mutex<Data>>, phones: Arc<Mutex<Phones>>) -> Router {
    let state = Connection {
        authorization: token.into(),
        phones,
        data,
        viewers: Default::default(),
        renders: Arc::new(Semaphore::new(1)),
        motion: Arc::new(Semaphore::new(1)),
        uploads: Arc::new(Semaphore::new(4)),
    };
    Router::new()
        .route("/v1/status", get(status))
        .route(
            "/v1/feedback",
            post(super::stream::feedback).layer(axum::extract::DefaultBodyLimit::max(2048)),
        )
        .route("/v1/events", get(super::stream::events))
        .route("/v1/control", post(super::controls::submit))
        .route(
            "/v1/live/{revision}",
            post(super::stream::live).layer(axum::extract::DefaultBodyLimit::max(2048)),
        )
        .route("/v1/mcp/decision", post(super::approvals::decide))
        .route("/v1/jobs", get(job_list))
        .route("/v1/jobs/{id}", get(job))
        .route(
            "/v1/robot/{revision}",
            post(super::robot::render).layer(axum::extract::DefaultBodyLimit::max(2048)),
        )
        .route("/v1/sessions/{id}", get(session))
        .route("/v1/batches/{id}/{offset}", get(batch))
        .route("/v1/cameras/{id}/frame", post(frame))
        .route("/v1/cameras/{id}/poses", post(super::poses::ingest))
        .route("/v1/cameras/{id}/diagnostics", post(super::journal::ingest))
        .route_layer(middleware::from_fn_with_state(state.clone(), authenticate))
        .with_state(state)
}

async fn authenticate(
    State(state): State<Connection>,
    mut request: Request,
    next: Next,
) -> Result<Response, StatusCode> {
    let bearer = request
        .headers()
        .get(header::AUTHORIZATION)
        .and_then(|value| value.to_str().ok())
        .and_then(|value| value.strip_prefix("Bearer "))
        .filter(|token| token.len() == 48)
        .ok_or(StatusCode::UNAUTHORIZED)?;
    let path = request.uri().path();
    let camera = path
        .strip_prefix("/v1/cameras/")
        .and_then(|rest| rest.split('/').next());
    // Authorize the same literal publisher ID the route handler will receive.
    if let Some(id) = camera {
        validate_id(id)?;
    }
    if bool::from(bearer.as_bytes().ct_eq(state.authorization.as_bytes())) {
        if let Some(id) = camera {
            if state
                .phones
                .lock()
                .map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)?
                .registered(id)
            {
                return Err(StatusCode::FORBIDDEN);
            }
        }
        return Ok(next.run(request).await);
    }
    let claimed = request
        .headers()
        .get("x-ozton-phone")
        .map(|value| value.to_str().map_err(|_| StatusCode::BAD_REQUEST))
        .transpose()?;
    if let Some(id) = claimed {
        validate_id(id)?;
    }
    let registering = path == "/v1/status"
        && request.method() == axum::http::Method::GET
        && state
            .phones
            .lock()
            .map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)?
            .accepts(bearer);
    if registering {
        let phones = Arc::clone(&state.phones);
        let token = bearer.to_owned();
        let id = claimed.map(str::to_owned);
        tokio::task::spawn_blocking(move || {
            phones
                .lock()
                .map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)?
                .enroll(&token, id)
        })
        .await
        .map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)??;
    }
    let revoked = state
        .phones
        .lock()
        .map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)?
        .authenticate(bearer, claimed, camera)?;
    let streaming = path == "/v1/events" || path.starts_with("/v1/live/");
    if camera.is_some() {
        request.extensions_mut().insert(Arc::clone(&revoked));
    }
    let response = next.run(request).await;
    if !streaming {
        return Ok(response);
    }
    // Revocation must also close already-authorized, long-lived responses.
    Ok(response.map(|body| {
        Body::from_stream(body.into_data_stream().take_while(move |_| {
            std::future::ready(!revoked.load(std::sync::atomic::Ordering::Acquire))
        }))
    }))
}

async fn status(State(state): State<Connection>, headers: HeaderMap) -> Json<serde_json::Value> {
    let mut status = snapshot(&state);
    if let Some(id) = headers
        .get("x-ozton-phone")
        .and_then(|value| value.to_str().ok())
    {
        let sequence = state
            .data
            .lock()
            .ok()
            .and_then(|data| {
                data.cameras
                    .get(id)?
                    .snapshot
                    .pose
                    .as_ref()
                    .map(|pose| pose.value.sequence)
            })
            .unwrap_or(0);
        status["camera_sequence"] = sequence.into();
    }
    Json(status)
}

pub(super) fn snapshot(state: &Connection) -> serde_json::Value {
    let mut data = state.data.lock().expect("companion data lock poisoned");
    data.last_status_poll = Some(Instant::now());
    let mut payload = serde_json::json!({
        "schema_version": 1,
        "streaming": true,
        "paper": true,
        "motion": data.motion,
        "controls": data.controls,
        "field_map": crate::field_map::field_map().identity,
        "sessions": data.sessions,
        "robot_tag": data.robot_tag
    });
    if let Some(requests) = &data.approvals {
        payload["mcp_requests"] = requests.status();
        payload["agents"] = data
            .agents
            .iter()
            .filter(|a| !a.pending())
            .map(|a| {
                serde_json::json!({
                    "id":a.id, "client":a.name, "working":a.working(), "read_only":a.read_only
                })
            })
            .collect::<Vec<_>>()
            .into();
    }
    if let Some(robot) = &data.robot {
        payload["robot_revision"] = robot.revision.into();
    }
    if !data.robot_tags.is_empty() {
        payload["robot_tags"] = serde_json::json!(data.robot_tags);
    }
    let runs = data.runs_dir.clone();
    drop(data);
    let root = runs.as_deref().and_then(std::path::Path::parent);
    payload["jobs"] = root
        .map(|dir| jobs::list(Some(dir), false))
        .unwrap_or_default()
        .into();
    payload["batches"] = serde_json::json!(root.map(progress::summaries).unwrap_or_default());
    payload
}

async fn job_list(State(state): State<Connection>) -> Json<Vec<serde_json::Value>> {
    let dir = state.data.lock().unwrap().runs_dir.clone();
    Json(
        dir.as_deref()
            .and_then(std::path::Path::parent)
            .map(|root| jobs::list(Some(root), true))
            .unwrap_or_default(),
    )
}

async fn job(
    State(state): State<Connection>,
    Path(id): Path<String>,
) -> Result<Json<serde_json::Value>, StatusCode> {
    let dir = state.data.lock().unwrap().runs_dir.clone();
    dir.as_deref()
        .and_then(std::path::Path::parent)
        .and_then(|root| jobs::status(&id, Some(root)))
        .map(Json)
        .ok_or(StatusCode::NOT_FOUND)
}

async fn session(
    State(state): State<Connection>,
    Path(id): Path<u64>,
) -> Result<Json<super::FieldSnapshot>, StatusCode> {
    let data = state.data.lock().expect("companion data lock poisoned");
    data.sessions
        .iter()
        .find(|s| s.id == id)
        .and_then(|s| s.frame)
        .map(Json)
        .ok_or(StatusCode::NOT_FOUND)
}

async fn batch(
    State(state): State<Connection>,
    Path((id, offset)): Path<(String, usize)>,
) -> Result<Json<Vec<progress::Run>>, StatusCode> {
    let runs = state
        .data
        .lock()
        .expect("companion data lock poisoned")
        .runs_dir
        .clone();
    runs.as_deref()
        .and_then(std::path::Path::parent)
        .and_then(|project| progress::results(project, &id, offset))
        .map(Json)
        .ok_or(StatusCode::NOT_FOUND)
}

pub(super) fn upload_revocation(request: &Request) -> Option<Arc<AtomicBool>> {
    request.extensions().get::<Arc<AtomicBool>>().cloned()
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
    let revoked = upload_revocation(&request);
    let bytes = body(request, "image/jpeg", MAX_JPEG).await?;
    tokio::task::spawn_blocking(move || {
        let _permit = permit;
        let mut reader = ImageReader::with_format(Cursor::new(bytes), ImageFormat::Jpeg);
        let mut limits = Limits::default();
        limits.max_image_width = Some(MAX_EDGE);
        limits.max_image_height = Some(MAX_EDGE);
        limits.max_alloc = Some(u64::from(MAX_EDGE).pow(2) * 8);
        reader.limits(limits);
        let image = reader
            .decode()
            .map(image::DynamicImage::into_rgba8)
            .map_err(|_| StatusCode::UNPROCESSABLE_ENTITY)?;
        let frame = Arc::new(Frame {
            sequence,
            width: image.width() as usize,
            height: image.height() as usize,
            rgba: image.into_raw(),
        });
        store(&state.data, id, revoked.as_deref(), |camera, _| {
            replace(&mut camera.frame, frame, sequence, |frame| frame.sequence)
        })
    })
    .await
    .map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)?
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
