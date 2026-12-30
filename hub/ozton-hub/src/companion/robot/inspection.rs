use axum::{
    extract::{Path, State},
    http::{header, StatusCode},
    response::{IntoResponse, Response},
    Json,
};

use super::{Rendered, ViewRequest, SIZE};
use crate::companion::http::Connection;

pub(in crate::companion) async fn render(
    State(state): State<Connection>,
    Path(revision): Path<u64>,
    Json(request): Json<ViewRequest>,
) -> Result<Response, StatusCode> {
    if request.session.is_some() || !request.valid() {
        return Err(StatusCode::BAD_REQUEST);
    }
    let permit = tokio::time::timeout(
        std::time::Duration::from_millis(500),
        state.renders.acquire_owned(),
    )
    .await
    .map_err(|_| StatusCode::TOO_MANY_REQUESTS)?
    .map_err(|_| StatusCode::SERVICE_UNAVAILABLE)?;
    let (view, dir) = {
        let data = state.data.lock().unwrap();
        (
            data.robot
                .clone()
                .filter(|v| v.revision == revision)
                .ok_or(StatusCode::NOT_FOUND)?,
            data.runs_dir.clone(),
        )
    };
    let live = if let (Some(id), Some(index)) = (&request.job, request.worker) {
        let root = dir
            .as_deref()
            .and_then(std::path::Path::parent)
            .ok_or(StatusCode::NOT_FOUND)?;
        Some(
            ozton_simulation_runner::batch::jobs::watch(root, id, index)
                .ok_or(StatusCode::NOT_FOUND)?,
        )
    } else {
        None
    };
    tokio::task::spawn_blocking(move || {
        let _permit = permit;
        match request.render(view, live, None, SIZE)? {
            Rendered::Hit(hit) => Ok(Json(hit).into_response()),
            Rendered::Frame { projection, jpeg } => {
                let matrix = serde_json::to_string(&projection)
                    .map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)?;
                Ok((
                    [
                        (header::CONTENT_TYPE, "image/jpeg"),
                        (header::CACHE_CONTROL, "no-store"),
                        (
                            axum::http::HeaderName::from_static("x-ozton-projection"),
                            matrix.as_str(),
                        ),
                    ],
                    jpeg,
                )
                    .into_response())
            }
        }
    })
    .await
    .map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)?
}
