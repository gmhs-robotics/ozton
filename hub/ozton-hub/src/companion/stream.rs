//! A pull-driven HTTP body keeps one render in flight and skips missed ticks.
//! Each packet starts with two big-endian u32 lengths, then JSON and an optional binary payload.
use std::{
    convert::Infallible,
    sync::{Arc, Mutex},
    time::Duration,
};

use axum::{
    body::Body,
    extract::{Path, State},
    http::{header, StatusCode},
    response::{IntoResponse, Response},
    Json,
};
use futures_util::stream::{self, Stream};
use tokio::time::{interval, Interval, MissedTickBehavior};

mod motion;
mod sample;
use sample::sample;

use super::{
    http::{snapshot, Connection},
    robot::ViewRequest,
};

const HEARTBEAT: Duration = Duration::from_secs(1);
const STATUS_INTERVAL: Duration = Duration::from_millis(150);
const VIEW_INTERVAL: Duration = Duration::from_millis(40);

fn clock(period: Duration) -> Interval {
    let mut timer = interval(period);
    timer.set_missed_tick_behavior(MissedTickBehavior::Skip);
    timer
}

fn packet(metadata: &[u8], image: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(8 + metadata.len() + image.len());
    out.extend((metadata.len() as u32).to_be_bytes());
    out.extend((image.len() as u32).to_be_bytes());
    out.extend(metadata);
    out.extend(image);
    out
}

fn response(stream: impl Stream<Item = Result<Vec<u8>, Infallible>> + Send + 'static) -> Response {
    (
        [
            (header::CONTENT_TYPE, "application/vnd.ozton.stream"),
            (header::CACHE_CONTROL, "no-store"),
        ],
        Body::from_stream(stream),
    )
        .into_response()
}

pub(super) async fn events(State(state): State<Connection>) -> Response {
    response(stream::unfold(
        (state, clock(STATUS_INTERVAL), Vec::new()),
        |(state, mut timer, previous)| async move {
            // Heartbeats bound disconnect detection even with an idle workspace.
            let start = tokio::time::Instant::now();
            loop {
                timer.tick().await;
                let bytes = serde_json::to_vec(&snapshot(&state)).ok()?;
                if bytes != previous || start.elapsed() >= HEARTBEAT {
                    return Some((Ok(packet(&bytes, &[])), (state, timer, bytes)));
                }
            }
        },
    ))
}

mod feedback;
use feedback::Viewer;
pub(super) use feedback::{feedback, Viewers};

pub(super) async fn live(
    State(state): State<Connection>,
    Path(revision): Path<u64>,
    Json(view): Json<ViewRequest>,
) -> Result<Response, StatusCode> {
    if !view.valid() || view.pick.is_some() || view.job.is_some() == view.session.is_some() {
        return Err(StatusCode::BAD_REQUEST);
    }
    let local = view.motion;
    if local && !state.data.lock().unwrap().motion {
        return Err(StatusCode::FORBIDDEN);
    }
    let mut nonce = [0; 16];
    getrandom::fill(&mut nonce).map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)?;
    let stream_id = hex::encode(nonce);
    let viewer = Arc::new(Mutex::new(Viewer {
        view,
        sent: 0,
        displayed: 0,
        installing: 0,
    }));
    {
        let mut viewers = state.viewers.lock().unwrap();
        viewers.retain(|_, v| v.strong_count() > 0);
        viewers.insert(stream_id.clone(), Arc::downgrade(&viewer));
    }
    let period = if local {
        Duration::from_secs_f64(1. / 60.)
    } else {
        VIEW_INTERVAL
    };
    let initial = (
        state,
        viewer,
        stream_id,
        clock(period),
        None,
        motion::Layout::default(),
    );
    Ok(response(stream::unfold(
        initial,
        move |(state, viewer, stream_id, mut timer, previous, mut layout)| async move {
            let start = tokio::time::Instant::now();
            loop {
                timer.tick().await;
                if local && !state.data.lock().ok()?.motion {
                    return None;
                }
                let view = {
                    let active = viewer.lock().unwrap();
                    if let Some(timeout) = active.blocked() {
                        if start.elapsed() >= timeout {
                            return None;
                        }
                        continue;
                    }
                    active.view.clone()
                };

                let Some(sample) = sample(&state, revision, &view) else {
                    // A worker may still be responding to its first scene request.
                    if start.elapsed() >= HEARTBEAT {
                        return None;
                    }
                    continue;
                };
                let frame = sample.frame;
                if previous
                    .as_ref()
                    .is_some_and(|(last, camera)| *last == frame && *camera == view)
                    && start.elapsed() < HEARTBEAT
                {
                    continue;
                }
                let sequence = {
                    let mut active = viewer.lock().unwrap();
                    active.sent += 1;
                    active.sent
                };
                let id = stream_id.clone();
                let mut camera = view.clone();
                camera.pose = frame.pose;
                // A GPU readback for another viewer must not stall pose updates.
                let slots = if local { &state.motion } else { &state.renders };
                let permit = slots.clone().acquire_owned().await.ok()?;
                let (bytes, next, install) = tokio::task::spawn_blocking(move || {
                    let _permit = permit;
                    let (bytes, install) = if local {
                        motion::encode(sample, &id, sequence, &mut layout)?
                    } else {
                        (sample.encode(camera, sequence, id)?, false)
                    };
                    Some((bytes, layout, install))
                })
                .await
                .ok()??;
                if local && !state.data.lock().ok()?.motion {
                    return None;
                }
                if install {
                    viewer.lock().ok()?.installing = sequence;
                }
                return Some((
                    Ok(bytes),
                    (state, viewer, stream_id, timer, Some((frame, view)), next),
                ));
            }
        },
    )))
}

#[cfg(test)]
pub(super) mod tests;

#[cfg(test)]
mod motion_tests;
