//! Cumulative acknowledgments bound queued frames across HTTP and TCP.
use std::{
    collections::HashMap,
    sync::{Arc, Mutex, Weak},
};

use axum::{extract::State, http::StatusCode, Json};

use super::{Connection, ViewRequest};

pub(in crate::companion) type Viewers = Arc<Mutex<HashMap<String, Weak<Mutex<Viewer>>>>>;

pub(in crate::companion) struct Viewer {
    pub(super) _session: Option<Arc<()>>,
    pub(super) view: ViewRequest,
    pub(super) sent: u64,
    pub(super) displayed: u64,
    pub(super) installing: u64,
}

#[derive(serde::Deserialize)]
pub(in crate::companion) struct Feedback {
    stream: String,
    sequence: u64,
    view: ViewRequest,
}

pub(in crate::companion) async fn feedback(
    State(state): State<Connection>,
    Json(input): Json<Feedback>,
) -> Result<StatusCode, StatusCode> {
    let viewer = state
        .viewers
        .lock()
        .unwrap()
        .get(&input.stream)
        .and_then(Weak::upgrade)
        .ok_or(StatusCode::NOT_FOUND)?;
    let mut active = viewer.lock().unwrap();
    let v = input.view;
    if !v.valid()
        || v.pick.is_some()
        || v.motion != active.view.motion
        || v.job != active.view.job
        || v.worker != active.view.worker
        || v.session != active.view.session
        || input.sequence > active.sent
    {
        return Err(StatusCode::BAD_REQUEST);
    }
    if input.sequence >= active.displayed {
        active.displayed = input.sequence;
        // Local camera gestures need no new server-side rendering. Keep the
        // encoding negotiated on the first request for the whole stream.
        if !v.motion {
            active.view = v;
        }
    }
    Ok(StatusCode::NO_CONTENT)
}

impl Viewer {
    pub(super) fn blocked(&self) -> Option<std::time::Duration> {
        use std::time::Duration;
        // Wait for installation before sending any replaceable poses.
        if self.installing > self.displayed {
            return Some(Duration::from_secs(60));
        }
        // Allow 200 ms of small updates on high-RTT links, fewer large JPEGs.
        let limit = if self.view.motion { 12 } else { 3 };
        (self.sent - self.displayed >= limit).then_some(Duration::from_secs(3))
    }
}
